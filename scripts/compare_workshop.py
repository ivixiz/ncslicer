#!/usr/bin/env python3
"""Compare Photon Workshop and native support jobs. Uses numpy and scipy."""
import argparse
from contextlib import nullcontext
import csv
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import zipfile

import numpy as np


def layer_edges(data):
    header = 48 + 4 * struct.unpack_from('<I', data, 24)[0]
    count, encoding = struct.unpack_from('<II', data, header - 8)
    if (data[:4] != b'{==\0' or encoding != 1 or len(data) != header + 17 * count + 8
            or data[-8:] != b'--]\0==}\0'):
        raise ValueError('unsupported pwszImg')
    return np.frombuffer(data, np.dtype([('xy', '<f4', 4), ('up', 'u1')]), count, header)


def section_width(job, x, y, indices):
    """Horizontal chord through a point, using the original float contours."""
    with zipfile.ZipFile(job) as z:
        layers = {p['layer_index']: p for p in json.loads(z.read('layers_controller.conf'))['paras']}
        for index in indices:
            meta = layers[index]
            edges = layer_edges(z.read(f'layer_images/layer_{index}.pwszImg'))
            x0, y0, x1, y1 = edges['xy'].astype(float).T
            valid = (y0 <= y) & (y < y1)
            intercepts = x0[valid] + (x1 - x0)[valid] * (y - y0[valid]) / (y1 - y0)[valid]
            order = np.argsort(intercepts)
            delta = edges['up'][valid][order].astype(int) * 2 - 1
            winding = np.cumsum(delta)
            if len(winding) and winding[-1]:
                raise ValueError(f'open section on layer {index}')
            cuts = intercepts[order][(winding == 0) != (winding == delta)]
            width = next((b - a for a, b in zip(cuts[::2], cuts[1::2]) if a <= x < b), 0.)
            yield dict(layer=index, z_mm=meta['layer_minheight'] + meta['layer_thickness'] / 2,
                       width_mm=width)


def layer_events(data, resolution, bed):
    """Scan nonzero winding at pixel centres. Return sparse packed XY transitions."""
    edges = layer_edges(data)
    count = len(edges)
    w, h = resolution
    x0, y0, x1, y1 = edges['xy'].astype(float).T
    if np.any(y0 > y1):
        raise ValueError('unsorted segment endpoints')
    # Half-open intervals assign every shared vertex to exactly one scan.
    def row(y):
        return np.clip(np.ceil(y * (h / bed[1]) + (h - 1) / 2), 0, h).astype(int)
    start, stop = row(y0), row(y1)
    lengths = stop - start
    i = np.repeat(np.arange(count), lengths)
    row_id = np.arange(i.size) + (stop - np.cumsum(lengths))[i]
    y = (row_id - (h - 1) / 2) * (bed[1] / h)
    x = x0[i] + (x1[i] - x0[i]) * (y - y0[i]) / (y1[i] - y0[i])
    col = np.clip(np.ceil(x * (w / bed[0]) + (w - 1) / 2), 0, w).astype(int)
    pixel = row_id * (w + 1) + col
    order = np.argsort(pixel, kind='stable')
    delta = edges['up'][i[order]].astype(int) * 2 - 1
    winding = np.cumsum(delta)
    # Shared boundaries generate cancelling events at the same pixel.
    changes = (winding == 0) != (winding == delta)
    runs = pixel[order][changes]
    if len(runs) % 2 or np.any(runs[::2] // (w + 1) != runs[1::2] // (w + 1)):
        raise ValueError('unclosed scanline')
    return runs


def length(runs):
    return int(np.sum(runs[1::2] - runs[::2]))


def profile(z):
    m = json.loads(z.read('anycubic_photon_resins.pwsp'))['machine_type']
    return (m['res_x'], m['res_y']), (m['print_xsize'], m['print_ysize'])


def probe_holes(path, index):
    """Measure enclosed voids on the finished layer, including intersections with feet."""
    from scipy import ndimage
    with zipfile.ZipFile(path) as job:
        resolution, bed = profile(job)
        runs = layer_events(job.read(f'layer_images/layer_{index}.pwszImg'), resolution, bed)
    dx, dy = np.divide(bed, resolution)
    result = dict(job=path.name, layer=index, holes=[], area_mm2=length(runs) * dx * dy)
    if not len(runs):
        return result
    y, x = np.divmod(runs, resolution[0] + 1)
    # Pad the crop so all exterior pixels connect to a single background.
    mask = np.zeros((np.ptp(y) + 3, np.ptp(x) + 3), dtype=np.uint8)
    np.bitwise_xor.at(mask, (y - y.min() + 1, x - x.min() + 1), 1)
    np.bitwise_xor.accumulate(mask, axis=1, out=mask)
    voids, _ = ndimage.label(mask == 0)
    areas = np.bincount(voids.ravel())
    x0, y0 = x.min(), y.min()
    for i, (ys, xs) in enumerate(ndimage.find_objects(voids), 1):
        if i != voids[0, 0]:
            result['holes'].append(dict(area_mm2=areas[i] * dx * dy,
                                        width_mm=(xs.stop - xs.start) * dx,
                                        height_mm=(ys.stop - ys.start) * dy,
                                        x_mm=((xs.start + xs.stop) / 2 + x0 - 1) * dx - bed[0] / 2,
                                        y_mm=((ys.start + ys.stop) / 2 + y0 - 1) * dy - bed[1] / 2))
    return result


def outside_model(runs, model):
    """Subtract a sorted scanline mask. At coincident edges toggle the model first."""
    if not len(model) or not len(runs):
        return runs
    visible = np.searchsorted(model, runs, side='right') % 2 == 0
    cut = np.searchsorted(runs, model, side='left') % 2 == 1
    return np.sort(np.concatenate([runs[visible], model[cut]]))


def compare_layers(reference, actual, output, limit=None, exclude_model=None, min_z=None):
    mask = zipfile.ZipFile(exclude_model) if exclude_model else nullcontext()
    with mask as model, zipfile.ZipFile(reference) as ref, zipfile.ZipFile(actual) as job:
        resolution, bed = profile(ref)
        r2, b2 = profile(job)
        if r2 != resolution or not np.allclose(b2, bed, rtol=0, atol=1e-5):
            raise ValueError('different printer geometry')
        mm2 = float(np.prod(bed) / np.prod(resolution))
        def paras(z):
            return {p['layer_index']: p for p in json.loads(z.read('layers_controller.conf'))['paras']}
        a, b = paras(ref), paras(job)
        if model is not None:
            rm, bm = profile(model)
            if rm != resolution or not np.allclose(bm, bed, rtol=0, atol=1e-5):
                raise ValueError('different printer geometry in model mask')
            mask_layers = paras(model)
            if mask_layers.keys() != a.keys():
                raise ValueError('model mask must cover the reference layer range')
        indices = sorted(a.keys() | b.keys())[:limit]
        if min_z is not None:
            def midpoint(i):
                p = a.get(i) or b[i]
                return p['layer_minheight'] + p['layer_thickness'] / 2
            indices = [i for i in indices if midpoint(i) >= min_z]
            if not indices:
                raise ValueError('no layers in selected height range')
        total = np.zeros(4, dtype='int64')
        volumes = np.zeros(2)
        with output.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('layer', 'z_mm', 'reference_mm2', 'native_mm2', 'delta_mm2',
                             'missing_px', 'extra_px', 'xor_px', 'iou'))
            for index in indices:
                meta = a.get(index) or b[index]
                if index in a and index in b:
                    for k in ('layer_minheight', 'layer_thickness'):
                        if abs(a[index][k] - b[index][k]) > 1e-5:
                            raise ValueError(f'layer {index} mismatched {k}')
                name = f'layer_images/layer_{index}.pwszImg'
                ra, rb = (layer_events(z.read(name), resolution, bed) if index in table
                          else np.empty(0, dtype=int) for z, table in ((ref, a), (job, b)))
                if model is not None and index in mask_layers:
                    for k in ('layer_minheight', 'layer_thickness'):
                        if abs(mask_layers[index][k] - meta[k]) > 1e-5:
                            raise ValueError(f'layer {index} mismatched mask {k}')
                    material = layer_events(model.read(name), resolution, bed)
                    ra, rb = outside_model(ra, material), outside_model(rb, material)
                na, nb = length(ra), length(rb)
                xor = length(np.sort(np.concatenate([ra, rb])))
                both = (na + nb - xor) // 2
                total += na, nb, both, xor
                dz = meta['layer_thickness']
                volumes += np.array([na, nb]) * mm2 * dz / 1000
                writer.writerow((index, meta['layer_minheight'] + dz / 2, na * mm2, nb * mm2,
                                 (nb - na) * mm2, na - both, nb - both, xor,
                                 both / (both + xor) if both + xor else 1))
        na, nb, both, xor = total.tolist()
        selection = {}
        if model is not None:
            selection['exclude_model'] = model.filename
        if min_z is not None:
            selection['min_z'] = min_z
        return dict(reference=ref.filename, native=job.filename, resolution=resolution, **selection,
                    layers=[len(a), len(b)], compared=len(indices), ml=volumes.tolist(),
                    missing_px=na-both, extra_px=nb-both, xor_px=xor,
                    iou=both / (both + xor) if both + xor else 1)


def import_project(path, cli, tmp):
    output = Path(tmp) / 'project.json'
    subprocess.run([cli, 'workshop-scene-import', path, output], check=True,
                   stdout=subprocess.DEVNULL)
    return json.loads(output.read_bytes())


def live_mesh(lib, project, node, source, tmp):
    """Run one object per session so a cache hit cannot mask regeneration."""
    obj = dict(node, workshop_supports=source)
    request = dict(revision=1, project=dict(project, objects=[obj]), object_ids=[1],
                   output_dir=str(tmp))
    session = lib.anycubic_live_create()
    try:
        lib.anycubic_live_revision(session, 1)
        report = json.loads(lib.anycubic_live_calculate(session, json.dumps(request).encode()))
    finally:
        lib.anycubic_live_free(session)
    if 'error' in report:
        raise ValueError(report['error'])
    part, = report['objects']
    if 'error' in part:
        raise ValueError(part['error'])
    with Path(part['path']).open('rb') as acv:
        magic, version, _, _, _, model, count, _ = struct.unpack('<8sI3f3I', acv.read(36))
        if magic != b'ACVSCN1\0' or version not in (1, 3):
            raise ValueError('unsupported live preview format')
        acv.seek(36 * model, 1)
        triangles = np.fromfile(acv, '<f4', count * 18).reshape(count, 3, 6)[:, :, :3].copy()
    contacts = np.array([c['contact_mm'] for c in part['automatic_points']], float).reshape(-1, 3)
    contacts[:, 2] += part['lift_mm']
    return part, triangles, contacts


def difference(a, b):
    """Symmetric mean of directed nearest-neighbour distances in mm."""
    from scipy.spatial import cKDTree
    if not len(a) or not len(b):
        return None
    ab = cKDTree(b).query(a)[0]
    ba = cKDTree(a).query(b)[0]
    return dict(reference_within_0_1_mm=int(np.count_nonzero(ab <= .1)),
                native_within_0_1_mm=int(np.count_nonzero(ba <= .1)),
                chamfer_mm=float((ab.mean() + ba.mean()) / 2),
                hausdorff_mm=float(max(ab.max(), ba.max())))


def contact_groups(reference, generated):
    """Measure archived tips by their original sampling stage on one object."""
    from scipy.spatial import cKDTree
    if not reference:
        return []
    points = np.array([tip['point_mm'] for tip in reference])
    distances = (cKDTree(generated).query(points)[0] if len(generated)
                 else np.full(len(points), np.inf))
    groups = {}
    for tip, distance in zip(reference, distances, strict=True):
        groups.setdefault((tip['attr'], tip['attr_child']), []).append(distance)
    rows = []
    for (attr, child), values in sorted(groups.items()):
        d = np.asarray(values)
        rows.append(dict(attr=attr, attr_child=child, reference=len(d),
                         within_0_01_mm=int(np.count_nonzero(d <= .01)),
                         within_0_1_mm=int(np.count_nonzero(d <= .1)),
                         within_0_5_mm=int(np.count_nonzero(d <= .5)),
                         median_mm=round(float(np.median(d)), 6) if len(generated) else None))
    return rows


def support_features(triangles, values):
    """Use ground cap fans and the separate inward ACV wall tail, in plate coordinates."""
    z = triangles[:, :, 2]
    base = triangles[(np.abs(z) < 1e-5).all(axis=1), :, :2]
    # The raft caps use a slab triangulation, roots have a central fan.
    radii = np.linalg.norm(base[:, 1:] - base[:, :1], axis=2)
    fans = base[np.abs(radii[:, 0] - radii[:, 1]) < 1e-4]
    centres, indices, counts = np.unique(fans[:, 0], axis=0, return_index=True, return_counts=True)
    mask = counts >= values['shpPolygonEdgeNumber']
    roots = centres[mask]
    diameters = 2 * np.linalg.norm(fans[indices[mask], 1] - roots, axis=1)
    # Live exporter appends exactly two wall triangles per edge, after all solids.
    n = values['baseHoleEdgeNum']
    end = len(triangles)
    holes = []
    while n >= 3 and end >= 2*n:
        ring = triangles[end - 2*n:end:2]
        if (not np.allclose(ring[:, :2, 2], 0, atol=1e-5)
                or not np.allclose(ring[:, 2, 2], values['baseHeight'], atol=1e-5)
                or not np.array_equal(ring[:, 1, :2], np.roll(ring[:, 0, :2], -1, axis=0))):
            break
        points = ring[:, 0, :2]
        if np.sum(points[:, 0] * np.roll(points[:, 1], -1)
                  - points[:, 1] * np.roll(points[:, 0], -1)) >= 0:
            break
        holes.append(points.mean(axis=0))
        end -= 2*n
    bounds = [triangles.min((0, 1)).tolist(), triangles.max((0, 1)).tolist()] if len(triangles) else None
    return dict(triangles=len(triangles), bounds_mm=bounds, roots=len(roots), holes=len(holes),
                root_diameters_mm=np.unique(np.round(diameters.astype(float), 3)).tolist()), roots, holes


def compare_scene(path, cli, lib_path, node_id):
    import ctypes as c
    lib = c.CDLL(str(lib_path.resolve()))
    lib.anycubic_live_create.restype = c.c_void_p
    lib.anycubic_live_revision.argtypes = [c.c_void_p, c.c_uint64]
    lib.anycubic_live_calculate.argtypes = [c.c_void_p, c.c_char_p]
    lib.anycubic_live_calculate.restype = c.c_char_p
    lib.anycubic_live_free.argtypes = [c.c_void_p]
    with tempfile.TemporaryDirectory() as tmp:
        project = import_project(path, cli, tmp)
        for obj in project['objects']:
            index = obj.get('workshop_node')
            if node_id is not None and node_id != index:
                continue
            if obj.get('workshop_supports') != 'saved':
                yield dict(node=index, skipped='no archived graph')
                continue
            graph = json.loads(subprocess.check_output([cli, 'workshop-scene-graph', path, str(index)]))
            points = np.array([v['point_mm'] for v in graph['contacts']]).reshape(-1, 3)
            trees = [t for t in graph['trees'] if t['valid'] and not t['merge_from']]
            manual = [c for c in graph['contacts'] if c.get('attr') == 0]
            result = dict(node=index, name=graph['name'], preset=obj['supports']['support_type'],
                          reference_manual=len(manual),
                          reference_contacts=len(points), reference_trees=len(trees),
                          reference_model_roots=sum(not t['ground_tree'] for t in trees),
                          reference_braces=len(graph['braces']))
            samples = []
            for source in ('saved', 'regenerate'):
                report, tri, contacts = live_mesh(lib, project, obj, source, tmp)
                metrics, roots, holes = support_features(tri, obj['supports']['workshop'])
                result[source] = dict(metrics, contacts=len(contacts),
                                      contact_error=difference(points, contacts),
                                      warnings=report['warnings'])
                if source == 'regenerate':
                    result[source]['contact_groups'] = contact_groups(graph['contacts'], contacts)
                samples.append((tri.reshape(-1, 3), roots, holes))
            if manual:
                # The manual benchmark only supplies the requested contact
                # locations and normals. No original shafts are reused.
                inputs = [dict(contact_mm=c['point_mm'], surface_normal=c['surface_normal'],
                               base_z_mm=None) for c in manual]
                settings = dict(obj['supports'], auto_generate=False, manual_points=inputs)
                report, tri, _ = live_mesh(lib, project, dict(obj, supports=settings), 'regenerate', tmp)
                metrics, _, _ = support_features(tri, obj['supports']['workshop'])
                result['manual'] = dict(metrics, routed=report['count'], warnings=report['warnings'])
            for key, a, b in zip(('vertex_samples', 'ground_centres', 'hole_centres'), *samples):
                result[key] = difference(a, b)
            yield result


def inventory(folders, cli):
    for folder in folders:
        for path in sorted(folder.rglob('*')):
            suffix = path.suffix.lower()
            if suffix == '.pwscene':
                with tempfile.TemporaryDirectory() as work:
                    p = import_project(path, cli, work)
                yield dict(scene=str(path), printer=p['config']['machine'],
                           parts=[dict(name=name, node=o.get('workshop_node'), pose=o['transform'],
                                       node_matrix=p['node_matrices'][str(o['workshop_node'])],
                                       support_matrix=p.get('support_matrices', {}).get(str(o['workshop_node'])),
                                       visible=o['visible'], manual=len(o['supports']['manual_points']),
                                       source=o.get('workshop_supports'), enabled=o['supports']['enabled'],
                                       preset=o['supports']['support_type'], values=o['supports']['workshop'])
                                  for name, o in zip(p['names'], p['objects'], strict=True)])
            elif suffix == '.pwsz':
                if not zipfile.is_zipfile(path):
                    yield dict(job=str(path), error='invalid PWSZ archive')
                    continue
                with zipfile.ZipFile(path) as z:
                    yield dict(job=str(path), software=json.loads(z.read('software_info.conf')),
                               machine=json.loads(z.read('anycubic_photon_resins.pwsp'))['machine_type'],
                               layers=json.loads(z.read('layers_controller.conf'))['count'])


def write_reports(output, catalog, scenes, layer_sets, support_masks=None):
    """Normalize inventory and benchmark JSON into portable, path-free CSVs."""
    import re
    output.mkdir(parents=True, exist_ok=True)

    def write(name, rows):
        if not rows:
            return
        with (output / name).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)

    profiles, poses = [], []
    for record in json.loads(catalog.read_bytes()):
        if 'scene' not in record:
            continue
        path = Path(record['scene'])
        for obj in record['parts']:
            profile_values = obj['values']
            if profile_values not in profiles:
                profiles.append(profile_values)
            row = dict(scene=path.parent.name + '/' + path.name, node=obj['node'], name=obj['name'],
                       enabled=obj['enabled'], source=obj['source'], preset=obj['preset'],
                       profile=profiles.index(profile_values) + 1, visible=obj['visible'],
                       manual_points=obj['manual'])
            for matrix in ('node_matrix', 'support_matrix'):
                row[matrix] = ' '.join(map(str, obj[matrix] or []))
            for key, value in obj['pose'].items():
                if isinstance(value, list):
                    row.update({key + '_' + axis: v for axis, v in zip('xyz', value, strict=True)})
                else:
                    row[key] = value
            poses.append(row)
    write('poses.csv', poses)
    write('profiles.csv', [dict(profile=i, **p) for i, p in enumerate(profiles, 1)])

    objects, groups = [], []
    for path in sorted(scenes):
        doc = json.loads(path.read_bytes())
        for part in doc['parts']:
            if 'skipped' in part:
                continue
            saved, fresh = part['saved'], part['regenerate']
            def matched(m):
                return (m['contact_error'] or {}).get('reference_within_0_1_mm', 0)
            missing = sum(int(n) - int(k) for k, n in re.findall(
                r'only (\d+)/(\d+) mandatory contacts routed', ' '.join(fresh['warnings'])))
            row = dict(scene=Path(doc['scene']).stem, node=part['node'], name=part['name'],
                       preset=part['preset'], reference=part['reference_contacts'],
                       manual=part['reference_manual'], trees=part['reference_trees'],
                       model_roots=part['reference_model_roots'], braces=part['reference_braces'],
                       saved=saved['contacts'], saved_match=matched(saved), auto=fresh['contacts'],
                       auto_match=matched(fresh), mandatory_missed=missing,
                       manual_routed=part.get('manual', {}).get('routed'))
            for tag, metrics in [('saved', saved), ('auto', fresh)]:
                row[tag + '_ground_fans'] = metrics['roots']
                row[tag + '_diameters_mm'] = ' '.join(map(str, metrics['root_diameters_mm']))
                row[tag + '_hole_rings'] = metrics['holes']
            delta = None
            if saved['bounds_mm'] and fresh['bounds_mm']:
                delta = np.subtract(fresh['bounds_mm'], saved['bounds_mm']).ravel()
            for i, key in enumerate(('min_x', 'min_y', 'min_z', 'max_x', 'max_y', 'max_z')):
                row[key + '_delta_mm'] = round(delta[i], 6) if delta is not None else None
            for key, metric in [('contacts', fresh['contact_error']), ('vertices', part['vertex_samples']),
                                ('feet', part['ground_centres']), ('holes', part['hole_centres'])]:
                for field in ('chamfer_mm', 'hausdorff_mm'):
                    row[key + '_' + field] = round(metric[field], 6) if metric else None
            objects.append(row)
            for group in fresh.get('contact_groups', []):
                groups.append(dict(scene=row['scene'], node=row['node'], **group))
    write('objects.csv', objects)
    write('contacts.csv', groups)

    layers, jobs = [], []
    for mode, directory in layer_sets:
        for path in sorted(directory.glob('*.csv')):
            report = json.loads(path.with_suffix('.json').read_bytes())
            with path.open(newline='') as stream:
                records = list(csv.DictReader(stream))
            if len(records) != report['compared']:
                raise ValueError(f'incomplete layer report for {path}')
            name = Path(report['reference']).name
            for r in records:
                for key in ('z_mm', 'reference_mm2', 'native_mm2', 'delta_mm2', 'iou'):
                    r[key] = round(float(r[key]), 9 if key == 'iou' else 6)
                layers.append(dict(job=name, mode=mode, **r))
            summary = dict(job=name, mode=mode, reference_layers=report['layers'][0],
                           native_layers=report['layers'][1], reference_ml=round(report['ml'][0], 6),
                           native_ml=round(report['ml'][1], 6), missing_px=report['missing_px'],
                           extra_px=report['extra_px'], xor_px=report['xor_px'],
                           iou=round(report['iou'], 9), first_iou=records[0]['iou'])
            for tag in ('reference', 'native'):
                holes = probe_holes(Path(report[tag]), 0)['holes']
                big = [hole for hole in holes if hole['area_mm2'] > 1.]
                summary[tag + '_voids'] = len(holes)
                summary[tag + '_voids_gt_1mm2'] = len(big)
                summary[tag + '_void_area_mm2'] = round(sum(h['area_mm2'] for h in holes), 5)
                for key in ('width_mm', 'height_mm', 'area_mm2'):
                    summary[tag + '_median_' + key] = round(float(np.median([h[key] for h in big])), 5) if big else None
            if support_masks is not None:
                mask_path = support_masks / ('mask-' + mode) / (path.stem + '.json')
                mask = json.loads(mask_path.read_bytes())
                if (any(report[k] != mask[k] for k in ('reference', 'native', 'resolution', 'layers'))
                        or not mask.get('exclude_model')):
                    raise ValueError(f'unmatched model subtraction for {path}')
                summary.update(support_min_z=mask['min_z'], support_layers=mask['compared'],
                               support_reference_ml=round(mask['ml'][0], 6),
                               support_native_ml=round(mask['ml'][1], 6),
                               support_missing_px=mask['missing_px'], support_extra_px=mask['extra_px'],
                               support_xor_px=mask['xor_px'], support_iou=round(mask['iou'], 9))
            jobs.append(summary)
    write('jobs.csv', jobs)
    write('layers.csv', layers)
    return dict(models=len(objects), poses=len(poses), profiles=len(profiles), jobs=len(jobs), layers=len(layers))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    layers = commands.add_parser('layers')
    layers.add_argument('reference', type=Path)
    layers.add_argument('actual', type=Path)
    layers.add_argument('output', type=Path)
    layers.add_argument('--limit', type=int)
    layers.add_argument('--exclude-model', type=Path, help='subtract a model-only PWSZ in the same pose')
    layers.add_argument('--min-z', type=float, help='lowest layer midpoint to compare in mm')
    width = commands.add_parser('width', help='measure horizontal layer chords at a given XY')
    width.add_argument('job', type=Path)
    width.add_argument('x', type=float)
    width.add_argument('y', type=float)
    width.add_argument('indices', type=int, nargs='+')
    holes = commands.add_parser('holes', help='measure enclosed voids after rasterization')
    holes.add_argument('job', type=Path)
    holes.add_argument('--layer', type=int, default=0)
    catalog = commands.add_parser('inventory')
    catalog.add_argument('folders', type=Path, nargs='+')
    catalog.add_argument('--cli', default='target/release/anycubicstudio')
    scene = commands.add_parser('scene', help='regenerate the exact Windows scene and compare to its graph')
    scene.add_argument('reference', type=Path)
    scene.add_argument('--cli', default='target/release/anycubicstudio')
    scene.add_argument('--lib', type=Path, default=Path('target/release/libanycubicstudio.so'))
    scene.add_argument('--node', type=int)
    reports = commands.add_parser('reports', help='combine inventory, scene and layer reports as CSV')
    reports.add_argument('output', type=Path)
    reports.add_argument('inventory', type=Path)
    reports.add_argument('scenes', type=Path, nargs='+')
    reports.add_argument('--saved', type=Path, help='directory with paired layers CSV and JSON')
    reports.add_argument('--auto', type=Path, help='directory with regenerated layers CSV and JSON')
    reports.add_argument('--support-masks', type=Path, help='parent directory of mask-saved and mask-auto')
    args = parser.parse_args()
    if args.command == 'layers':
        result = compare_layers(args.reference, args.actual, args.output, args.limit,
                                args.exclude_model, args.min_z)
    elif args.command == 'reports':
        inputs = [('saved', args.saved), ('auto', args.auto)]
        result = write_reports(args.output, args.inventory, args.scenes,
                               [(name, d) for name, d in inputs if d], args.support_masks)
    elif args.command == 'width':
        result = list(section_width(args.job, args.x, args.y, args.indices))
    elif args.command == 'holes':
        result = probe_holes(args.job, args.layer)
    elif args.command == 'scene':
        result = dict(scene=str(args.reference),
                      parts=list(compare_scene(args.reference, args.cli, args.lib, args.node)))
    else:
        result = list(inventory(args.folders, args.cli))
    print(json.dumps(result, indent=2, ensure_ascii=False))
