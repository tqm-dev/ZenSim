# Writing panel.js

A project's own panel in the viewer: its buttons, lamps and whatever else only that project needs. It is one JavaScript module in the machine folder (`samples/<name>/machine/panel.js`), next to `io_model.yaml`. It is optional: without it the viewer shows only its common panel.

- The Backend serves it as `/api/panel.js`, and the viewer shows it at the bottom of the view. In a headset it is among the panels at the hand.
- The Backend looks for the file at startup. After a change, reload the page; no build is needed.
- It exports one function, which fills `element`. What it returns (optional) is called when the panel goes away.

```js
export default function mount(element, viewer) {
  element.append(
    viewer.lamps([{name: 'ready', label: 'Ready'}]),
    viewer.switches([{name: 'start', label: 'Start', key: 'KeyS'}]),
  );
}
```

## What `viewer` has

| Function | Description |
|---|---|
| `switches([{name, label, key}])` | An element with buttons for [`switches`](io_model.md#switches) of `io_model.yaml`, by their names: on only while pressed. `key` (optional) is the keyboard key that presses it ([KeyboardEvent.code](https://developer.mozilla.org/docs/Web/API/KeyboardEvent/code), e.g. `ArrowLeft`) |
| `lamps([{name, label}])` | An element with [`lamps`](io_model.md#lamps) of `io_model.yaml`, by their names |
| `holdButtons([{name, label, key}], onChange)` | The same buttons for a use of your own: `onChange(name, on)` is called at each change. Returns `{element, held, enable(on), show(names)}`: `held.has(name)` tells whether one is held |
| `onState(listener)` | Calls `listener` with the Backend's state message about 10 times a second (`null`: no connection) |
| `remoteControl({port, machine, keys})` | For a project with a [control server](#a-control-server): sends it the held keys and the headset's controllers. Returns the elements `buttons` (`keys`: `[{label, key}]`, buttons that stand for their keys) and `controllers` (shown only in a headset: hands the controllers over to `machine`, the name it shows, and back), `connected()`, and `url(path)`: the address of `path` on the control server, for `fetch` (over https the viewer passes it on, so do not write the address yourself) |
| `takeControllers(handler)` | In a headset: gives the controllers to the panel, or back to the viewer with `null` (`remoteControl` does this by itself) |

While the panel has the controllers, the sticks do not move the viewer, and the right controller's buttons are the panel's. The left one's (put the model back, show the panels) and pointing with the trigger stay with the viewer.

The `handler` of `takeControllers`:

| Key | Description |
|---|---|
| `update(inputSources, delta)` | Called at each frame, `delta` seconds after the last. `inputSources`: the controllers that are seen, each `{handedness, profiles, gamepad: {mapping, axes, buttons: [{pressed, touched, value}]}}` as in WebXR (`XRInputSource`, [WebXR Gamepads Module](https://www.w3.org/TR/webxr-gamepads-module-1/)). The axes of a hand that points at a panel are 0: its stick scrolls |
| `end()` | Called when the controllers are given back, also when the headset is left |

## A control server

A machine that takes its commands over the network can have a control server: a program in a container of its own that turns what the browser sends into the machine's commands. The browser sends the keys and the controllers as they are; **what each key, stick and button does is decided in the server**.

The drone and the rover have one each, in `control/`: `remote_control.py` takes the browsers' messages (their format is at its top), and `server.py` turns the inputs into commands. `docker-compose.yaml` next to it runs the server.

## Appearance

The viewer's styles apply. Put styles of your own in a `<style>` inside `element`. The panel keeps to the view beside the open side panel, and the buttons wrap when they do not fit. On a phone (a window narrower than 700 px or lower than 500 px) the side panel starts closed. For an arrangement of your own in a small window, see `samples/rover/machine/panel.js`. The class `headset-only` shows an element only in a headset, and `page-only` only on the page. In a headset each change of the panel is drawn anew, which costs a frame: do not show values there that change all the time.
