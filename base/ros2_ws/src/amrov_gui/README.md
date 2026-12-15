# amrov_gui: the control screen

![Dashboard](../../../images/screen/dashboard.png)

A small Python web server and one page written without any external library, so it works with no internet. The 3D view is drawn with WebGL.

```mermaid
flowchart LR
    B[Browser] <-->|state 4 times a second, commands| S[server.py]
    S <--> R[(ROS 2 topics)]
    S --> F[store.py<br/>logs, video, snapshots, missions]
```

| File | Part |
|---|---|
| `amrov_gui/server.py`, `store.py` | Server, saved files |
| `web/index.html`, `app.css` | The eight pages and their look |
| `web/core.js`, `pages.js` | Data, controls, pages |
| `web/map3d.js`, `views.js` | 3D map, sonar, photo map, charts, instruments |

It listens on `127.0.0.1:8080` only. **It has no password**, so do not open it to a network.
