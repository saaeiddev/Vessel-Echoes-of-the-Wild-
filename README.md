# VESSEL: ECHOES OF THE WILD

A third-person 3D adventure prototype about a wandering consciousness that can inhabit different living beings and explore the world through their unique abilities.

**The Forgotten Valley** is the first playable chapter. Discover the Wild Fox, the Human Scout, and the Ancient Stoneback, then use each vessel's abilities to overcome environmental challenges and awaken the Sanctuary.

## Gameplay

- **The Echo** — leave a host and move through the world in spiritual form.
- **Wild Fox** — sprint, dash, and activate Scent Vision to reveal a hidden trail.
- **Human Scout** — interact with the ancient rune mechanism and open the sealed gate.
- **Ancient Stoneback** — use a powerful impact ability to break the cracked stone wall.
- **Exploration** — travel through a forest valley with ruins, a river crossing, environmental puzzles, and a final sanctuary.
- **Progress and settings** — save-game and settings storage use browser storage when available, with local fallbacks.

## Controls

| Input | Action |
| --- | --- |
| W / A / S / D | Move |
| Mouse | Look around (drag while playing; pointer lock is requested when available) |
| Left Shift | Sprint |
| Space | Jump |
| E | Possess the highlighted living host |
| Q | Leave the current host and return to The Echo |
| F | Use the current body's special ability |
| Mouse wheel | Zoom the camera |
| Esc | Pause / resume |

A standard browser gamepad is also supported through the Gamepad API. Touch controls are enabled when the game is hosted in a compatible Pillowfort environment.

## Run locally

The game is a static browser project. Serve the repository over HTTP; opening `index.html` directly with `file://` is not supported because the game loads ES modules and local assets.

With Python 3 installed:

```bash
python -m http.server 8000
```

Then open [http://localhost:8000](http://localhost:8000).

Use a modern desktop browser with WebGL enabled. The first load requires an internet connection because Three.js and its GLTF loader are resolved through the jsDelivr CDN. Pillowfort storage and touch-gamepad scripts are optional integrations; the game includes browser-storage fallbacks.

## Project structure

```text
.
├── index.html              # Game shell, HUD, menus, styles, and import map
├── dist/
│   └── bundle.js           # Browser-ready JavaScript bundle
├── src/
│   ├── main.ts             # Application entry point
│   ├── game.ts             # Game loop, input, camera, possession, mission flow
│   ├── bodies.ts           # Vessel models, movement, animation, and abilities
│   ├── world.ts            # Forgotten Valley environment and level interactions
│   ├── ui.ts               # Menus, HUD, prompts, and mission UI
│   ├── audio.ts            # Music and sound playback
│   ├── platform.ts         # Save data, settings, and platform integrations
│   └── types.ts            # Shared TypeScript types
├── assets/
│   ├── models/             # GLB character and environment models
│   ├── textures/           # Environment textures
│   ├── audio/              # Music, ambience, and sound effects
│   └── fonts/              # Spectral typeface and its OFL license
├── scripts/                # Asset-generation helper scripts
├── pillowfort/             # Pillowfort platform type definitions
└── LICENSES.txt            # Third-party license notices
```

## Technology

- Three.js and WebGL for real-time 3D rendering.
- GLB / glTF models for characters and environment assets.
- TypeScript source in `src/`, with a prebuilt browser bundle in `dist/bundle.js`.
- Browser storage with optional Pillowfort storage integration.

The supplied archive does not include a package manifest or a documented TypeScript build command. The included `dist/bundle.js` is the ready-to-run browser bundle.

## Build and asset scripts

The repository includes `scripts/build_models.py` and `scripts/build_sfx.py` as asset-generation utilities. Their Python dependencies and exact regeneration workflow should be checked before using them; they are not required to run the prebuilt browser game.

## Licensing

Review `LICENSES.txt` and `assets/fonts/OFL.txt` before redistributing or modifying bundled third-party components and assets. The presence of third-party license notices does not mean every game asset is covered by one single license.

## Import and publish the game

The repository includes an import-and-deploy workflow. After enabling GitHub Pages (Settings → Pages → Build and deployment → Source → **GitHub Actions**), upload the original `vessel-echoes-of-wild-*.zip` archive to the repository root using **Add file → Upload files** and commit it to `main`.

The workflow will safely extract the source code and assets, remove the uploaded ZIP from the repository, deploy the browser game to GitHub Pages, and attempt to capture real browser screenshots for this README.

Expected game URL after a successful deployment:

[Play VESSEL online](https://saaeiddev.github.io/Vessel-Echoes-of-the-Wild-/)

## Licensing notes

Third-party components and assets may have separate terms. Check `LICENSES.txt` and the bundled font license before redistributing the project.
