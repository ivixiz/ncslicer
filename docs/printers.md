# Printer connections and commands

[← NCSlicer](../README.md) · [Cloud login](#cloud-authentication) · [CLI reference](#cli-command-reference) · [Rust API](#using-it-as-a-rust-library) · [LAN](#lan-api)

The Rust CLI and library support Anycubic Cloud and the local network
protocol. For the desktop controls, see the [Device tab](desktop.md#gui-cloud-workflow).

> **Warning:** `cloud-start`, `cloud-start-pcb`, `cloud-exposure-start`,
> `cloud-pause`, `cloud-resume`, `cloud-stop`, and MQTT control commands operate
> real hardware. A one-layer file with zero lift does **not** disable the
> firmware's initial Z homing and non-editable checks. Remove the build
> platform before using `cloud-start-pcb` for photoresist work, and protect
> eyes and skin from UV.

## Cloud Authentication

The program supports the same browser OAuth flow as Photon Workshop. It does
not accept or store an account password: credentials are entered only on the
Anycubic login page. To create or refresh a configuration:

```bash
cargo run -- cloud-login ./global_config.ini
```

The command opens the Anycubic page. After login, copy the final
`acpws://login?...` callback address (or only its `code`) back to the terminal.
For GUI use, select a config path and press `Log in / refresh account…`.

For scripts that open the browser separately:

```bash
cargo run -- cloud-login-url
printf '%s' '<ACPWS_CALLBACK>' | \
  cargo run -- cloud-login-complete ./global_config.ini
```

The resulting OAuth `accessToken` is saved with Unix mode `0600` where the
platform supports permissions. It is exchanged for a short-lived `XX-Token`:

```text
POST /v3/public/loginWithAccessToken
```

Typical file location on Windows:

```text
%LOCALAPPDATA%\ANYCUBIC\AnycubicPhotonWorkshop_V4.1.8\global_config.ini
```

An existing Workshop file is still accepted. When running from Linux with a
mounted Windows partition, provide its actual path. Do not copy
`global_config.ini` into the repository or expose its contents in logs.

The embedded `WORKSHOP_APP_SECRET` is a shared Photon Workshop application key, not a user secret. It is identical across accounts for this SDK version and is not derived from the user's password. The actual secrets are the `accessToken`, `XX-Token`, refresh token, and pre-signed upload URLs.

## Quick Start via CLI

Run all commands from the project root. In the examples below, replace values enclosed in angle brackets; do not type the brackets themselves.

The positional order is now uniform wherever the same values occur:

```text
<CONFIG> <PRINTER_ID> <OPERATION-SPECIFIC VALUE>
```

The public Rust methods follow the same rule: `printer_id` comes before a file,
Cloud file id, or project id.

### 1. Find the printer's Cloud ID

```bash
cargo run -- cloud-status <PATH_TO_GLOBAL_CONFIG.INI>
```

Detailed Cloud status:

```bash
cargo run -- cloud-status-detail <PATH_TO_GLOBAL_CONFIG.INI>
```

### 2. Validate a PWSZ file locally

This command does not send anything over the network:

```bash
cargo run -- pwsz <FILE.PWSZ>
```

Check the printer model, LCD resolution, build-area dimensions, and layer count.

The file extension alone does not guarantee compatibility; the application must perform this validation before issuing a start command.

### 3. Upload a file

```bash
cargo run -- cloud-upload \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <FILE.PWSZ>
```

The command reserves storage space, performs the file `PUT`, registers the Cloud file, and calls `sendFile`. It **does not start printing**. Save the printed `cloud_file_id`.

### 4. Wait for the file to be parsed

```bash
cargo run -- cloud-inspect <PATH_TO_GLOBAL_CONFIG.INI>
```

Before starting, the target file should have a non-zero `gcode_id` and a completed `parse_status`. Do not poll the Cloud more often than once every few seconds because the server applies rate limiting.

### 5. Start printing

```bash
cargo run -- cloud-start \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <CLOUD_FILE_ID> \
  [--resin-preheating on|off] \
  [--automatic-resin-feed on|off] \
  [--stirring-minutes 0..60] \
  [--intelligent-release on|off] \
  [--failure-detection on|off] \
  [--light-off-compensation on|off] \
  [--smart-speed on|off] \
  [--automatic-top-up on|off] \
  [--platform-offset-compensation on|off] \
  [--camera-timelapse on|off] \
  [--ai-detection on|off]
```

Omitted options use the same defaults as the GUI: failure detection and
light-off compensation on, everything else off. A stirring value of `0`
disables stirring.

A successful response contains a `msgid`, but this only indicates that the Cloud accepted the command. To confirm that printing actually started, locate the newly created project.

For a one-layer PCB file, use the separate start mode only after removing the
build platform:

```bash
cargo run -- cloud-start-pcb \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <CLOUD_FILE_ID>
```

This sends all confirmed editable M7 Pro preparation flags as zero, including
automatic resin feeding and heating. It does not and cannot disable
firmware-controlled homing or non-editable checks. The command also fails
closed unless Cloud reports the target printer online and in the observed idle
state.

To light only one of the firmware's built-in diagnostic patterns without
starting a print project or issuing a Z command:

```bash
cargo run -- cloud-exposure-start \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID> <1|2|4> <SECONDS>

cargo run -- cloud-exposure-stop \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>
```

This diagnostic command cannot display a Gerber/PWSZ layer. The start command
is limited to 300 seconds by the client and refuses to run unless the target
printer is observed online and idle.

### 6. Monitor the project state

```bash
cargo run -- cloud-projects <PATH_TO_GLOBAL_CONFIG.INI>
```

Find the new project using its `printer_id`, `gcode_id`, and filename. The safe
pause/resume/stop commands resolve this project automatically, so normal CLI
usage does not require copying its `id`. The field is still useful for
monitoring and advanced explicit control. Never substitute `cloud_file_id` or
`gcode_id` for a `project_id`.

### 7. Pause, resume, and cancel

```bash
cargo run -- cloud-pause \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>

cargo run -- cloud-resume \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>

cargo run -- cloud-stop \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>
```

Each command first lists recent projects for the printer. It sends the order
only when exactly one project has a known active status and no completion
timestamp. It refuses to act when there are no active projects, multiple
candidates, or an unknown non-terminal status.

For advanced use, an exact project can still be controlled explicitly:

```bash
cargo run -- cloud-pause-project  <CONFIG> <PRINTER_ID> <PROJECT_ID>
cargo run -- cloud-resume-project <CONFIG> <PRINTER_ID> <PROJECT_ID>
cargo run -- cloud-stop-project   <CONFIG> <PRINTER_ID> <PROJECT_ID>
```

After sending a control command, run `cloud-projects` again and monitor the state transition. A `msgid` alone does not guarantee that the operation has completed.

## CLI Command Reference

| Command                                           | Purpose                                         | Effect                 |
| ------------------------------------------------- | ----------------------------------------------- | ---------------------- |
| `cargo run --`                                    | Search for LAN printers via SSDP for 10 seconds | Read-only              |
| `cargo run -- <HOST> <INFO_PORT>`                 | `GET http://HOST:PORT/info`                     | Read-only              |
| `cargo run -- pwsz <FILE>`                        | Validate PWSZ metadata                          | Local, read-only       |
| `pwsz-viewer-scene <PWSZ> <ACV>`                  | Decode an existing job's layers for the Viewer  | Local file creation    |
| `cargo run --release -- slice <INPUT> <PWSZ>`     | Slice STL/3MF/STEP/IGES or an SVG mask           | Local file creation    |
| `slicer-default-config <JSON>`                    | Write the complete default slicer configuration | Local file creation    |
| `viewer <MODEL> [SLICE_OPTIONS]`                  | Generate a temporary scene and inspect it        | Local GUI/read-only    |
| `viewer-scene <MODEL> <ACV> [SLICE_OPTIONS]`      | Export the internal viewer scene without a GUI   | Local file creation    |
| `gui [OBJECT ...]`                                | Open the unified model/PCB plate editor          | Local GUI; buttons may invoke Cloud |
| `project-viewer-scene <JSON> <ACV>`               | Export a unified scene for inspection             | Local file creation    |
| `project-object-viewer-scene <JSON> <INDEX> <ACV>` | Export one selectable object in the common alignment frame | Local file creation |
| `project-model-viewer-scene <JSON> <INDEX> <ACV>` | Export transformed mesh only, without slicing/support generation | Local file creation |
| `project-slice <JSON> <PWSZ>`                     | Slice a serialized model/PCB scene                | Local file creation    |
| `project-slice-with-viewer <JSON> <PWSZ> <ACV>`   | Prepare once and write both the job and matching layer scene | Local file creation |
| `pcb-default-config <JSON>`                       | Write the default PCB exposure configuration      | Local file creation    |
| `pcb-viewer-scene <GERBER> <ACV> [PCB_OPTIONS]`   | Compose Gerber/DRL and export exact LCD preview    | Local file creation    |
| `pcb-slice <GERBER> <PWSZ> [PCB_OPTIONS]`         | Create a one-layer PCB photoresist exposure job    | Local file creation    |
| `cloud-login <CONFIG>`                            | Browser OAuth login; save token without collecting a password | Modifies local config |
| `cloud-login-url`                                 | Print Workshop's OAuth authorization URL          | Read-only              |
| `cloud-login-complete <CONFIG> [CALLBACK_OR_CODE]` | Exchange OAuth callback/code and save the token   | Modifies local config  |
| `cloud-status <CONFIG>`                           | List Cloud printers                             | Read-only              |
| `cloud-status-detail <CONFIG>`                    | List printers and detailed status               | Read-only              |
| `cloud-inspect <CONFIG>`                          | Show recent Cloud files and projects            | Read-only              |
| `cloud-file-status <CONFIG> <FILE_ID>`            | Read one uploaded file's parse state            | Read-only              |
| `cloud-slice-info <CONFIG> <GCODE_ID>`            | Read Cloud slice metadata for a parsed file      | Read-only              |
| `cloud-projects <CONFIG>`                         | Show recent projects and their states           | Read-only              |
| `cloud-upload <CONFIG> <PRINTER_ID> <FILE>`       | Upload and deliver a file without starting it   | Modifies Cloud storage |
| `cloud-start <CONFIG> <PRINTER_ID> <FILE_ID> [PRINT_OPTIONS]` | Start a file with Workshop print-function flags, `order_id=1` | Active command |
| `cloud-start-pcb <CONFIG> <PRINTER_ID> <FILE_ID>` | Start a PCB file with confirmed editable preparation flags disabled | Active command |
| `cloud-exposure-start <CONFIG> <PRINTER_ID> <1\|2\|4> <SECONDS>` | Run a built-in LCD pattern, `order_id=301` | Active UV command |
| `cloud-exposure-stop <CONFIG> <PRINTER_ID>`       | Stop the built-in LCD test, `order_id=302`      | Active command         |
| `cloud-pause <CONFIG> <PRINTER_ID>`               | Safely resolve and pause the active project     | Active command         |
| `cloud-resume <CONFIG> <PRINTER_ID>`              | Safely resolve and resume the active project    | Active command         |
| `cloud-stop <CONFIG> <PRINTER_ID>`                | Safely resolve and cancel the active project    | Active command         |
| `cloud-*-project <CONFIG> <PRINTER_ID> <PROJECT_ID>` | Explicit advanced project control            | Active command         |

For `cloud-status`, `cloud-status-detail`, `cloud-inspect`, and `cloud-upload`, you can optionally pass a different HTTPS API root as the final argument. The default is:

```text
https://cloud-universe.anycubic.com/p/p/workbench/api
```

## Cloud Project States

Numeric values should be preserved in logs in their original form, since Anycubic may extend the enum in future firmware versions.

| `print_status` | Observed/externally confirmed meaning |
| -------------: | ------------------------------------- |
|            `1` | printing                              |
|            `2` | complete                              |
|            `3` | cancelled                             |
|            `4` | downloading                           |
|            `5` | checking                              |
|            `6` | preheating                            |
|            `7` | slicing                               |
|            `9` | levelling                             |

On the tested M7 Pro, `device_status = 1` meant **online**, while `is_printing = 1` meant **free/idle**. These are Cloud status codes, not JSON booleans.

## Using It as a Rust Library

### Reading Cloud state

```rust
use anycubicstudio::cloud::CloudClient;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cloud = CloudClient::from_global_config(
        r"C:\path\to\global_config.ini",
    )?;

    for printer in cloud.list_printers().await? {
        println!(
            "id={:?} model={:?} online={:?} print_state={:?}",
            printer.id,
            printer.model,
            printer.device_status,
            printer.is_printing,
        );
    }

    for project in cloud.list_projects(20).await? {
        println!(
            "project={} printer={:?} progress={:?} status={:?}",
            project.id,
            project.printer_id,
            project.progress_percent,
            project.print_status,
        );
    }

    Ok(())
}
```

### Uploading and controlling

```rust
use anycubicstudio::cloud::CloudClient;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cloud = CloudClient::from_global_config(
        r"C:\path\to\global_config.ini",
    )?;

    let printer_id = 123_456;

    // Uploads and sends the file to the printer, but does not start printing.
    let transfer = cloud
        .upload_pwsz_to_printer(printer_id, "job.pwsz")
        .await?;

    println!("cloud_file_id={}", transfer.cloud_file_id);

    // The operations below actively control the hardware. They are left
    // commented out so that copying this example cannot start the printer.
    //
    // Before calling start, the application should validate the file model,
    // wait for Cloud parsing to complete, and obtain explicit user confirmation:
    //
    // let ack = cloud
    //     .start_cloud_print(printer_id, transfer.cloud_file_id)
    //     .await?;
    //
    // println!("start accepted: {}", ack.message_id);
    //
    // Safe high-level calls resolve exactly one active project themselves:
    // cloud.pause_active_cloud_print(printer_id).await?;
    // cloud.resume_active_cloud_print(printer_id).await?;
    // cloud.stop_active_cloud_print(printer_id).await?;
    //
    // Explicit project-id variants remain available for advanced clients:
    // let project_id = 123_456_789_u64;
    // cloud.stop_cloud_print(printer_id, project_id).await?;

    Ok(())
}
```

In a real application, do not execute pause/resume/stop consecutively. After each command, wait for the corresponding report or project state change, and implement a timeout followed by a state re-check.

## LAN API

Workshop sends the following SSDP request:

```text
UDP 239.255.255.250:1900
ST: ac:3dprinter:lcd
```

If the printer responds, the sequence is:

```text
discover()
  → LOCATION / GET /info
  → authenticate(location, did)
  → decrypted LanInfo
  → Printer::connect(LanInfo)
  → MQTT/TLS query/control/report
```

Minimal example after obtaining the selected network interface's `host`, `port`, and MAC address:

```rust
use std::time::Duration;

use anycubicstudio::{
    Printer,
    commands::Command,
    discovery::{authenticate, fetch_location_info},
    protocol::workshop_did_from_mac,
    status::PrintProgress,
};

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let http = reqwest::Client::builder()
        .timeout(Duration::from_secs(10))
        .build()?;

    let location = fetch_location_info(&http, "192.168.1.100", 18910).await?;
    let did = workshop_did_from_mac([0x02, 0x00, 0x00, 0x00, 0x00, 0x01]);

    let lan_info = authenticate(&http, &location, &did).await?;

    let printer = Printer::connect(lan_info).await?;

    let msgid = printer.query(Command::print_query()).await?;

    let reply = printer
        .wait_for_msgid(&msgid, Duration::from_secs(10))
        .await?;

    println!("progress={:?}", PrintProgress::from_report(&reply));

    // LanInfo contains active MQTT credentials. Do not persist or print
    // the entire structure.

    printer.disconnect().await?;

    Ok(())
}
```

Port `18910` above is only an example. Use the port provided in the SSDP `LOCATION`; the library intentionally does not guess it. Workshop's fallback MQTT port is `8883`, but an explicit port from `LanInfo.broker` takes precedence.

### Confirmed LAN commands

| Constructor                              | MQTT `type`     | `action`    | Purpose                                           |
| ---------------------------------------- | --------------- | ----------- | ------------------------------------------------- |
| `Command::status_query()`                | `status`        | `query`     | General status                                    |
| `Command::lan_info_query()`              | `lanInfo`       | `query`     | LAN information                                   |
| `Command::print_query()`                 | `print`         | `query`     | Print status                                      |
| `Command::peripherie_query()`            | `peripherie`    | `query`     | Peripherals                                       |
| `Command::light_query()`                 | `light`         | `query`     | Light status                                      |
| `Command::auto_operation_status()`       | `autoOperation` | `getStatus` | Automatic functions/telemetry                     |
| `Command::signal_strength_query()`       | `properties`    | `read`      | Wi-Fi signal strength                             |
| `Command::connection_properties_query()` | `properties`    | `read`      | Connection property                               |
| `Command::pause()`                       | `print`         | `pause`     | Pause                                             |
| `Command::resume()`                      | `print`         | `resume`    | Resume                                            |
| `Command::stop()`                        | `print`         | `stop`      | Stop                                              |
| `Command::light(bool)`                   | `light`         | `control`   | Light control                                     |
| `Command::start_print(...)`              | `print`         | `start`     | Start a LAN print with explicitly supplied fields |

`Command::start_print` does not fill in unknown `task_mode`, `filetype`, or `project_type` values. The caller must obtain them from a verified source.

## Error Handling and Monitoring

All library methods return `anycubicstudio::Result<T>`. The main error variants are:

* `Http`, `Io`, `Mqtt`, `MqttConnection` — transport errors;
* `Timeout`, `Disconnected` — waiting for a report timed out or the connection was lost;
* `Cloud` — the server rejected a Cloud request;
* `BootstrapRejected` — the printer rejected LAN bootstrap;
* `Protocol` — a required field is missing or an operation is unsafe;
* `Json`, `Zip`, `Base64` — corrupted or malformed data.

Recommended Cloud monitoring loop:

1. Save the `msgid` of the command that was sent.
2. Poll `list_projects()` at a reasonable interval with a timeout.
3. Match the project using `printer_id`, `gcode_id`, and timestamp together.
4. Do not treat HTTP 200 as proof that the physical operation was performed.
5. After `stop`, wait for `print_status = 3` or a confirmed idle state.
6. After a network error, re-read the current state before blindly repeating an active command.

For LAN, use `Printer::reports()` and `Printer::wait_for_msgid()`. Older firmware versions may not return a `msgid`; in that case, a timeout means **"not confirmed"**, not necessarily **"not executed."**
