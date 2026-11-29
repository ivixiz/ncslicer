/* Isolated Windows x64 bridge for Photon Workshop 4.1.8 geometry exports. */
#include <stddef.h>

typedef unsigned int Word;
typedef unsigned long long Size;
typedef void *Handle;
#define IMPORT __declspec(dllimport)
IMPORT Handle GetStdHandle(Word);
IMPORT int WriteFile(Handle, const void *, Word, Word *, Handle);
IMPORT int ReadFile(Handle, void *, Word, Word *, Handle);
IMPORT Handle CreateFileW(const wchar_t *, Word, Word, Handle, Word, Word, Handle);
IMPORT int CloseHandle(Handle);
IMPORT Word GetFileSize(Handle, Word *);
IMPORT Word GetEnvironmentVariableW(const wchar_t *, wchar_t *, Word);
IMPORT int SetDllDirectoryW(const wchar_t *);
IMPORT Handle LoadLibraryW(const wchar_t *);
IMPORT Handle GetProcAddress(Handle, const char *);
IMPORT void ExitProcess(Word);

int _fltused;
enum { MAGIC = 0x31475357, LIMIT = 512 * 1024 * 1024 };

typedef struct {
    Word magic, operation, vertices, faces;
    float thickness, accuracy, cell, radius, cavity_volume;
    int filter, cavities, lattice;
    float contact[3], inward[3], inner_radius, outer_radius, depth, extension;
    Word keep_plug, inner_face_start;
} Request;

typedef struct {
    float *points, *points_end, *points_capacity;
    int *faces, *faces_end, *faces_capacity;
} PerforationMesh;

/* AcPerforateApi::Perforation::HoleParas, as passed by AppWorker. */
typedef struct {
    float start[3], end[3], reserved[3], inner_radius, outer_radius, offsets[2], angle;
    unsigned short flags;
    float x_scale, y_scale;
    unsigned char keep_plug;
    int shape;
} Hole;

_Static_assert(sizeof(Request) == 96, "geometry request layout");
_Static_assert(sizeof(PerforationMesh) == 0x30, "AcPerMesh layout");
_Static_assert(__builtin_offsetof(Hole, shape) == 0x48, "HoleParas layout");

static __declspec(noreturn) void fail(const char *message) {
    Word length = 0, written;
    while (message[length]) ++length;
    WriteFile(GetStdHandle((Word)-12), message, length, &written, 0);
    ExitProcess(1);
    __builtin_unreachable();
}

static Handle open_file(const wchar_t *name, Word access, Word disposition) {
    Handle file = CreateFileW(name, access, 1, 0, disposition, 0, 0);
    if (file == (Handle)-1) fail("Cannot open Workshop geometry exchange file");
    return file;
}

static Handle library(const wchar_t *name) {
    static wchar_t path[32768];
    Word length = GetEnvironmentVariableW(L"ANYCUBIC_WORKSHOP_WINDOWS_DIR", path, 32768);
    if (!length || length >= 32700 || !SetDllDirectoryW(path))
        fail("Cannot set Photon Workshop DLL directory");
    path[length++] = L'\\';
    do { path[length++] = *name; } while (*name++);
    Handle result = LoadLibraryW(path);
    if (!result) fail("Cannot load Photon Workshop geometry DLL or its dependencies");
    return result;
}

static Handle entry(Handle dll, const char *name) {
    Handle address = GetProcAddress(dll, name);
    if (!address) fail("Photon Workshop geometry export unavailable");
    return address;
}

static void write_all(Handle file, const void *data, Word size) {
    Word written;
    if (size && (!WriteFile(file, data, size, &written, 0) || written != size))
        fail("Cannot write Workshop geometry result");
}

static void write_mesh(const wchar_t *name, const float *points, int vertices,
                       const int *indices, int faces) {
    if (vertices < 0 || faces < 0 || (faces && (!vertices || !points || !indices)) ||
        ((Size)vertices + faces) * 12 > LIMIT)
        fail("Invalid Workshop geometry result");
    Handle file = open_file(name, 0x40000000, 2);
    Word header[] = {(Word)(faces ? vertices : 0), (Word)faces};
    write_all(file, header, sizeof(header));
    if (faces) {
        write_all(file, points, (Word)vertices * 12);
        write_all(file, indices, (Word)faces * 12);
    }
    CloseHandle(file);
}

typedef _Bool (*Progress)(int);
typedef void *(*Allocate)(Size);
static _Bool progress(int percent) { (void)percent; return 1; }

static _Bool same_mesh(const Request *request, const float *source, const int *source_faces,
                       const float *result, int vertices, const int *faces, int count) {
    if (!result || !faces || vertices != (int)request->vertices || count != (int)request->faces)
        return 0;
    for (Size i = 0; i < (Size)count * 3; ++i) {
        if ((Word)faces[i] >= (Word)vertices)
            return 0;
        const float *before = source + (Size)source_faces[i] * 3;
        const float *after = result + (Size)faces[i] * 3;
        if (before[0] != after[0] || before[1] != after[1] || before[2] != after[2])
            return 0;
    }
    return 1;
}

static void hollow(const Request *request, float *points, int *indices) {
    Handle mesh_dll = library(L"VoxMeshData.dll");
    Handle hollow_dll = library(L"VoxSDKTriangleHollow.dll");
    void (*mesh_construct)(void *) = entry(mesh_dll, "??0Mesh@VoxApi@@QEAA@XZ");
    void (*set_data)(void *, float *, int, int *, int) =
        entry(mesh_dll, "?setData@Mesh@VoxApi@@QEAAXPEAMHPEAHH@Z");
    int (*get_points)(void *, float **) = entry(mesh_dll, "?getVertices@Mesh@VoxApi@@QEAAHAEAPEAM@Z");
    int (*get_faces)(void *, int **) = entry(mesh_dll, "?getTriangles@Mesh@VoxApi@@QEAAHAEAPEAH@Z");
    void (*hollow_construct)(void *) = entry(hollow_dll, "??0TriangleHollowWithFilter@VoxApi@@QEAA@XZ");
    static Size mesh[2], engine[1];
    mesh_construct(mesh);
    set_data(mesh, points, (int)request->vertices, indices, (int)request->faces);
    hollow_construct(engine);

    void *shell = 0, *lattice = 0;
    const _Bool filter = request->filter != 2;
    const float volume = request->filter == 1 ? request->cavity_volume : -1.0f;
    const int count = request->filter == 0 ? request->cavities : -1;
    if (request->lattice == 2) {
        _Bool (*run)(void *, void **, const void *, float, float, _Bool, float, int, Progress) =
            entry(hollow_dll, "?hollow@TriangleHollowWithFilter@VoxApi@@QEAA_NAEAPEAVMesh@2@PEBV32@MM_NMHP6A_NH@Z@Z");
        run(engine, &shell, mesh, -request->thickness, request->accuracy, filter, volume, count, progress);
    } else {
        _Bool (*run)(void *, void **, void **, const void *, float, float, int, float, float,
                     _Bool, float, int, Progress) = entry(hollow_dll,
            "?hollowWithLattice@TriangleHollowWithFilter@VoxApi@@QEAA_NAEAPEAVMesh@2@0PEBV32@MMW4LatticeType@12@MM_NMHP6A_NH@Z@Z");
        run(engine, &shell, &lattice, mesh, -request->thickness, request->accuracy,
            request->lattice, request->cell, request->radius, filter, volume, count, progress);
    }
    if (!shell) fail("Photon Workshop could not hollow this model");
    void *parts[] = {shell, lattice};
    const wchar_t *paths[] = {L"result.bin", L"extra.bin"};
    for (int i = 0; i < 2; ++i) {
        float *vertices = 0;
        int *faces = 0;
        int vertex_count = parts[i] ? get_points(parts[i], &vertices) : 0;
        int face_count = parts[i] ? get_faces(parts[i], &faces) : 0;
        // On an invalid offset the SDK returns the untouched exterior copy.
        if (i == 0 && same_mesh(request, points, indices, vertices, vertex_count, faces, face_count))
            ExitProcess(2);
        write_mesh(paths[i], vertices, vertex_count, faces, face_count);
    }
}

/* Perforate consumes both std::vector buffers. MSVC stores the original
 * allocation before the aligned payload of vectors of at least 4096 bytes. */
static void *owned_vector(Allocate allocate, const void *source, Size bytes) {
    char *base = allocate(bytes + (bytes >= 4096 ? 39 : 0));
    if (!base) fail("Cannot allocate Workshop mesh vector");
    char *data = base;
    if (bytes >= 4096) {
        data = (char *)(((Size)base + 39) & ~31ULL);
        ((char **)data)[-1] = base;
    }
    for (Size i = 0; i < bytes; ++i)
        data[i] = ((const char *)source)[i];
    return data;
}

static void punch(const Request *request, const float *points, const int *indices, Allocate allocate) {
    Handle dll = library(L"AcPerforate.dll");
    void (*construct)(void *) = entry(dll, "??0Perforation@AcPerforateApi@@QEAA@XZ");
    void (*set_mesh)(void *, PerforationMesh *) = entry(dll, "?setMesh@Perforation@AcPerforateApi@@QEAAXPEAUAcPerMesh@12@@Z");
    void (*add_hole)(void *, const Hole *) = entry(dll, "?addHole@Perforation@AcPerforateApi@@QEAAXAEBUHoleParas@12@@Z");
    _Bool (*set_inner)(void *, int *, int) = entry(dll, "?setTrianglesProp@Perforation@AcPerforateApi@@QEAA_NPEAHH@Z");
    int (*get_inner)(void *, int **) = entry(dll, "?getTriangles@Perforation@AcPerforateApi@@QEAAHAEAPEAH@Z");
    int (*run)(void *, PerforationMesh *, Progress) = entry(dll, "?perforate@Perforation@AcPerforateApi@@QEAAHPEAUAcPerMesh@12@P6A_NH@Z@Z");
    static Size engine[1];
    static PerforationMesh result[2];
    static Hole hole;
    float *point_vector = owned_vector(allocate, points, (Size)request->vertices * 12);
    int *index_vector = owned_vector(allocate, indices, (Size)request->faces * 12);
    PerforationMesh mesh = {point_vector, point_vector + request->vertices * 3, point_vector + request->vertices * 3,
                            index_vector, index_vector + request->faces * 3, index_vector + request->faces * 3};
    for (int i = 0; i < 3; ++i) {
        hole.start[i] = request->contact[i] + request->inward[i] * request->depth;
        hole.end[i] = request->contact[i] - request->inward[i] * request->extension;
    }
    hole.inner_radius = request->inner_radius;
    hole.outer_radius = request->outer_radius;
    hole.angle = 15;
    hole.x_scale = hole.y_scale = 0.5f;
    hole.keep_plug = request->keep_plug != 0;
    construct(engine);
    set_mesh(engine, &mesh);
    add_hole(engine, &hole);
    int inner_count = (int)(request->faces - request->inner_face_start);
    int *inner = allocate((Size)inner_count * sizeof(*inner));
    if (inner_count && !inner) fail("Cannot allocate Workshop cavity face list");
    for (int i = 0; i < inner_count; ++i)
        inner[i] = (int)request->inner_face_start + i;
    set_inner(engine, inner, inner_count);
    int count = run(engine, result, progress);
    if (count != 1 && count != 2) fail("Photon Workshop could not drill at this point");
    if (!result[0].faces || result[0].faces_end <= result[0].faces)
        fail("Punching returned an empty model");
    const wchar_t *paths[] = {L"result.bin", L"extra.bin"};
    for (int i = 0; i < 2; ++i) {
        if (i >= count || !result[i].faces) {
            write_mesh(paths[i], 0, 0, 0, 0);
            continue;
        }
        write_mesh(paths[i], result[i].points, (int)((result[i].points_end - result[i].points) / 3),
                   result[i].faces, (int)((result[i].faces_end - result[i].faces) / 3));
    }
    inner_count = get_inner(engine, &inner);
    if (inner_count < 0 || inner_count > (result[0].faces_end - result[0].faces) / 3)
        fail("Invalid Workshop cavity face list");
    Handle file = open_file(L"inner.bin", 0x40000000, 2);
    write_all(file, inner, (Word)inner_count * sizeof(*inner));
    CloseHandle(file);
}

void start(void) {
    Handle runtime = LoadLibraryW(L"ucrtbase.dll");
    if (!runtime) fail("Windows C runtime unavailable");
    Allocate allocate = entry(runtime, "malloc");
    Handle file = open_file(L"request.bin", 0x80000000, 3);
    Word high = 0, read;
    Word size = GetFileSize(file, &high);
    if (high || size < sizeof(Request) || size > LIMIT) fail("Invalid geometry request size");
    Request *request = allocate(size);
    if (!request || !ReadFile(file, request, size, &read, 0) || read != size)
        fail("Cannot read Workshop geometry request");
    CloseHandle(file);
    if (request->magic != MAGIC || request->operation > 1 || !request->vertices || !request->faces ||
        request->inner_face_start > request->faces ||
        sizeof(Request) + ((Size)request->vertices + request->faces) * 12 != size)
        fail("Invalid geometry request layout");
    float *points = (float *)(request + 1);
    int *indices = (int *)(points + (Size)request->vertices * 3);
    for (Size i = 0; i < (Size)request->faces * 3; ++i)
        if ((Word)indices[i] >= request->vertices)
            fail("Invalid geometry request indices");
    if (request->operation) punch(request, points, indices, allocate);
    else hollow(request, points, indices);
    ExitProcess(0);
}
