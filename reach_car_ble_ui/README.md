# Reach_Car BLE Web UI

Static Web Bluetooth UI for the `Reach_Car` BLE module.

## What it does

- Connect to BLE devices exposing service `FFF0`
- Subscribe to `FFF1` notifications
- Write commands to `FFF2`
- Show TX/RX logs and device status

## Browser requirements

- Chrome or Edge on desktop
- HTTPS deployment, or `localhost` for local testing
- The BLE device must be physically near the computer using the page

Safari is not recommended because Web Bluetooth support is incomplete.

## Recommended repo setup

Recommended GitHub repo name:

```text
reach-car-ble-ui
```

Your GitHub account:

```text
https://github.com/Reach-001
```

## Cloudflare Pages deployment

Recommended public URL:

```text
https://gocart.reach001.top
```

1. Create a new repo under `Reach-001`, for example `reach-car-ble-ui`.
2. Upload the contents of this folder to that repo.
3. In Cloudflare, go to `Workers & Pages` -> `Create application` -> `Pages`.
4. Choose `Connect to Git`.
5. Authorize and select the GitHub repo you just created.
6. Use this folder as the project content:

```text
reach_car_ble_ui
```

7. Build settings:

```text
Framework preset: None
Build command: (leave empty)
Build output directory: /
```

8. After the first deploy, open `Custom domains`.
9. Bind:

```text
gocart.reach001.top
```

10. Wait for Cloudflare to issue HTTPS.

## Local testing

```bash
cd /Users/reach/Documents/Codex/2026-06-23/files-mentioned-by-the-user-5a31a8874f2bd46c3a3d31bfb5096bb6/reach_car_ble_ui
python3 -m http.server 8766
```

Then open:

```text
http://127.0.0.1:8766
```

## Current command assumptions

Quick buttons currently send text commands:

- `F`
- `B`
- `L`
- `R`
- `S`
- `PING`

If your MCU protocol changes later, edit the quick buttons and default payload handling in `index.html`.

## Important runtime limitation

This is a public website UI, but BLE still happens on the visitor's own computer:

- the browser must support Web Bluetooth
- the BLE device must be near that computer
- the user must manually click `连接设备`

This site does not create cloud-to-BLE remote control by itself.
