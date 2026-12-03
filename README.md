# MineFlight

MineFlight starts in the air in a single-engine airplane.

A second, blue-tinted airplane patrols a 600 m radius circle ahead of the starting area. Its blue **AI** marker shows its distance when visible. The autopilot uses the same flight physics as your airplane, surveys terrain before spawning, checks the terrain ahead, and manages throttle and stall recovery. It cruises roughly 300 m above the highest terrain along its patrol. Your controls and **R** restart affect your own airplane; the AI keeps flying its route.

- **Mouse** or **arrow keys** to aim the nose. The amber ring marks your aim, the green cross marks the airplane's nose, and the small green circle with wings marks the actual flight path. The assist uses elevator, ailerons, and rudder to bring the nose cross onto the ring.
- **A / D** rolls left or right while cursor steering stays active. Hold **W / S** to command nose-down or nose-up pitch and lock the aim ring to the nose. In flight, the assist limits the elevator based on angle of attack and load, and eases off a climb as airspeed drops. On the runway, the keys move the elevator directly for takeoff. Mouse and arrow steering resume from the nose direction when you release the pitch keys. **Q / E** applies left or right rudder while you can still move the cursor target.
- **Shift / Ctrl** increases or decreases throttle. **X** cuts throttle to idle.
- After a crash, press **R** to restart. An airborne start respawns above your current location, and a runway start returns you to the airfield. **V** cycles camera zoom through **1x / 1.5x / 2.5x**. **F4** switches between the airplane and the detached free camera.
- Hold **Z** for **4x aiming zoom** and finer mouse aiming. Release it to restore your selected **V** zoom level.
- Hold **C** and move the mouse to look around your airplane while keeping the flight-path target fixed. Release **C** to smoothly return to the chase view. **WASD**, **Q / E**, and throttle controls remain available while looking around.
- **Middle mouse button** designates the aircraft nearest the amber aim ring (screen center in free camera). A lock turns the aim ring and target marker red and shows range, speed, altitude above terrain, and closing speed; positive closing speed means you are getting closer. The lock follows the aircraft offscreen with an edge indicator. Click the locked aircraft again or click empty space to release it. Terrain blocking the view, destruction, or range beyond 8 km clears the lock.
- Hold **Left mouse button** to fire the forward-mounted gun. Press **R** in flight to reload. Reloading takes two seconds, and a progress bar follows the steering aim ring. Firing is disabled during reload, in free camera, after a crash, or with the cursor released.
- In solo flight, press **G** to select a carried bomb type and **B** to release one bomb. The HUD diamond shows the predicted impact and time to ground. A yellow ring marks the same point on the terrain. Light, medium and heavy bombs carve progressively larger craters. The stock airplane carries two of each.
- With an aircraft designated, align the **green nose cross** with the small amber **AIM** ring. This cue compensates for target motion, your airplane's inherited muzzle velocity, and gravity. The gun panel shows flight time or **TARGET OUT OF GUN RANGE**. The large steering ring commands the nose, and the gun fires along the aircraft's nose direction.
- **Esc** opens the pause menu and releases the mouse. Select **Resume** or press **Esc** again to keep flying. Select **Disconnect** to return to the main menu. Offline flight pauses while the menu is open. Multiplayer sessions continue running, and disconnecting as the host ends the session for everyone.

The Hornet-inspired HUD shows heading across the top, airspeed in knots on the left (km/h below it), and altitude above terrain in meters on the right. The pitch ladder follows the world horizon, and the bank scale below it shows roll. Throttle, vertical speed, angle of attack, and load factor are also displayed. A red aim ring and **STALL** indicate that the critical angle of attack has been exceeded. Aim lower to reduce angle of attack and add power to recover speed.

## Aircraft workshop

Press **F6** from offline flight or launch `./build/mine-flight --editor`. You shape the airframe from 10 cm voxels and fit it with prefab parts: engines, propellers, fuel tanks, ammunition boxes, the pilot and wheels. The game calculates the flight properties from the voxels; nothing is scaled from a stock airplane.

The workshop has four modes, chosen with the tabs at the top or **Tab** (**Shift + Tab** goes back). The left panel holds the current mode's tools. The inspector on the right shows the selected part and the analysis. The bar under the viewport switches the coloring, the overlay, the section cut and the camera views.

**New** asks for confirmation and then for an engine. The new design starts from that engine on the centerline, and you build the airframe around it. **Glider** starts from two seed voxels instead. **Stock** restores the stock airplane. **Ctrl+Z** and **Ctrl+Y** (or **Ctrl+Shift+Z**) undo and redo each click, stroke or move.

**Structure**

| Block (keys **1–5**) | Mass per voxel | Role |
| --- | --- | --- |
| Frame | 128 g | Structure; 1.8 kN crush load per column |
| Wing | 70 g | Cambered lifting surface |
| Stabilizer | 70 g | Symmetric lifting surface for tails, fins and canards |
| Ballast | 1 kg | Moves the center of gravity |
| Canopy | 50 g | Light cabin glazing |

- **V Place** adds voxels on the clicked face. Drag to keep drawing on that plane, so you can sweep out a wing in one stroke. **Right-click** erases, and **Alt + click** picks up a voxel's block and color. **E Erase** removes voxels by click or drag. **C Paint** recolors; **Shift + drag** changes the block type instead.
- The **brush** sets the size of Place, Erase, Paint and Line to 1, 3 or 5 cells (**[ ]**), as a cube or a sphere.
- **L Line** draws between two clicked points; right-click two voxels to cut a line instead. **B Box** fills the box between two corners; right-click two voxels to clear one. **F Fill** recolors the connected region of matching voxels; **Shift + click** changes its block type.
- **S Select** marks a box between two clicked voxels. The arrow keys and **Page Up / Page Down** move what it holds; with **Ctrl** they copy it. Its panel can delete, hollow out (keeping the shell), flip across the centerline, fill or paint it.
- **M Mirror** (on by default) repeats every edit across the centerline. **Copy left to right** rebuilds the right side from the left.
- Structure tools never change parts.

**Parts**

| Part | Size (cells) | Value | Mass |
| --- | --- | --- | --- |
| Flat 4 / Inline 6 / Radial 9 / V12 engine | 6×4×8 / 6×6×12 / 10×10×6 / 8×8×16 | 90 / 160 / 225 / 400 kW | 61 / 138 / 192 / 328 kg |
| Ammunition box S / M / L | 4×3×4 / 4×4×6 / 6×5×8 | 300 / 600 / 1200 standard rounds | 120 g per voxel |
| Fuel tank S / M / L | 4×3×4 / 4×4×6 / 6×5×8 | 40 / 85 / 210 liters | 50 g per voxel, dry |
| Pilot | 4×8×5 | one per aircraft | 80 kg |

- Click a card in the library, then a face in the viewport. The part sits against that face, centered on the clicked cell; **Shift + click** embeds it in the structure around the clicked cell instead. The preview is teal when the part fits, amber where it will replace structure voxels, and red where other parts or control surfaces block it. You can build into the gaps around an engine's cylinders. **R** turns the part so its length runs along Z, X or Y. With mirroring on, a part away from the centerline gets a twin on the other side, and one that crosses the centerline snaps onto it. **Esc** stops placing.
- **V Select** picks a part. A selected part can be turned (**R**), moved (**G**, then click where it goes; **Esc** puts it back) or deleted (**Delete**). Right-click a part while placing to remove it.
- **N Propeller** mounts on the clicked face and pulls away from it (up to eight). All engines add their power, and every propeller still attached takes an equal share of it. A selected propeller reverses with **R**, and dragging its colored X, Y or Z ring tilts it (**Shift** snaps to 15°, **Esc** cancels the drag).
- **B Pylon** installs a bomb mount on an open underside face of the fixed airframe. With **Mirror** enabled, it also installs the matching mount when there is space. Right-click the anchor voxel with the tool active to remove the pylon.
- **W Wheel** mounts below the clicked voxel (up to eight). With a wheel selected, **S** toggles steering and **[ ]** change strut length; the inspector also toggles brakes, and its rings tilt it.
- Fuel tanks set how much fuel the aircraft can carry and ammunition boxes how many rounds. Parts are voxels of their own block types, so they add mass, collide and take damage like the rest of the airframe.

The engine models live in [`game/assets/engines/`](game/assets/engines/). Edit the OBJ meshes in meters with +Y up, the nose facing −Z, and the mounting bounds starting at (0, 0, 0). Export closed solids with outward-facing triangles or convex faces. Use the material names from `engine_finishes.mtl` to select the in-game finishes. The Radial 9 uses aluminum, steel and dark steel. Rebuild and restart to load the updated meshes as 10 cm voxels.

**Controls**

- **+ L/R pair** creates mirrored roll surfaces and **+ group** creates one surface such as an elevator or rudder. **G Assign** drags over voxels to add them to the selected group; right-drag returns voxels to the fixed frame.
- Toggle **P**, **R** and **Y** to assign each group to pitch, roll or yaw. A group can take several axes, so elevons and ruddervators work. Each group also has a maximum deflection (**−/+**).
- The game works out which way each surface must move for each assigned axis, so a mirrored aileron pair needs no manual sign. **INV** reverses a group. Groups named with **L** and **R** prefixes pair up under mirroring, and **Rename** edits a name.
- The hinge is fitted automatically along the edge a group shares with the frame. A small root fitting gives an all-moving surface. **H Hinge** sets a manual hinge from two clicked voxels, and **Auto hinge** clears it.
- **V Select** picks a surface's group by clicking it; its rings set the surface's neutral angle. **P Test** moves each control axis in turn.

**Loadout**

- Choose **Light**, **Standard**, or **Heavy** ammunition and set how many rounds to carry. Light rounds take less space and deal less damage. Heavy rounds take more space and deal more damage.
- Set your starting fuel in liters. **Max** fills to the current limit as the design changes.
- Assign a **Light**, **Medium**, or **Heavy** bomb to each numbered pylon, or choose **Empty**. **Test Fly** and **Save** use these assignments.
- **Test Fly** uses the current loadout, and **Save** keeps it with the design. **R** reloads from the rounds aboard, and the engine loses thrust when fuel runs out. Restarting after a crash restores the starting loadout.
- The right edge of the flight screen, outside the HUD symbology, shows remaining fuel, fuel mass, total aircraft mass, and estimated time to empty at the current burn rate. Each liter adds 0.8 kg to the simulated mass, which falls as fuel burns.

**Analysis.** The inspector and the overlay (**O**) update as you build:

- mass, center of gravity, wing area, span, aspect ratio and wing loading
- stall speed, engine power, static thrust, thrust-to-weight, and the fuel and ammunition capacity
- the neutral point and static margin, the center of pressure at the preview angle of attack (**−/+**), and the pitch command needed to trim at 1.3 × stall speed
- the peak pitch, roll and yaw acceleration at 150 km/h

The overlay marks the CG, NP, CP, the pilot, lift on each wing strip, thrust lines, hinges and wheel contacts. **Checks** list the problems: no wings, no pilot, an engine without a propeller or a propeller without an engine, no fuel tank, an unstable or untrimmable design, a weak control axis, a loose surface, disconnected voxels, or low thrust.

**Views.** **X** cycles paint, block-type and control-group coloring. **Cut X/Y/Z** (or **K**) hides everything beyond a plane so you can reach the interior; **< >** (or **, .**) move it. **Middle-drag** orbits, **Shift + middle-drag** pans, **scroll** zooms, **Home** reframes, and **7 / 8 / 9** give the top, front and side views. Click **X**, **Y**, or **Z** on the guide in the upper-left of the viewport to align the camera with that axis.

**Flying.** **Enter** or **Test Fly** flies the design offline once it has a lifting surface and no loose voxels. **F6** returns to the workshop, and **R** after a crash restores the authored airplane. **Save** and **Load** (**Ctrl+S**, **Ctrl+O**) use `aircraft.wings` in the working directory. Earlier formats still load: their engine mounts become propellers, painted engine blocks become frame, and they need a pilot and engine from the Parts tab.

### How designs fly

Lifting voxels are grouped into panels by their thinnest direction: horizontal wings, vertical fins, or tilted planes such as dihedral and V-tails. Left and right halves stay separate. Each panel is cut into spanwise strips, and each strip has its own area, normal and quarter-chord point. Its lift slope comes from the panel's aspect ratio, and low-aspect panels stall later. Its flap effectiveness depends on how much of its chord can move. Tails behind the main wing fly in its downwash.

Every physics step evaluates each strip in its own local airflow, including the effect of rotation. Lift, induced and parasitic drag, stall, roll and pitch damping, dihedral stability and control moments therefore all follow from where the voxels are. The fuselage and other blocks add drag along each axis. Thrust acts at each propeller's mount along its direction, so offset propellers and lost propellers produce moments.

The flight-path controller offsets the player's nose target by the current angle of attack and sideslip. The cursor also commands rudder according to how far the target is to either side of the nose in aircraft axes. The autopilot aims along its desired flight path and manages stall recovery. The flight assist asks every design for the stock airplane's handling, scaled by the design's own inertia, and inverts the airframe's moments to choose pitch, roll and yaw commands. A surface that saturates is held at its limit while the other axes are solved again. A well-balanced design therefore flies like the stock airplane. Small surfaces, an aft center of gravity, a heavy wing loading or a weak engine show up as sluggish control, saturation, high stall speed or a lack of climb.

The stock airplane is an ordinary design: four control groups, a Radial 9 engine in the nose with its propeller, a fuel tank ahead of the cockpit, the pilot, an ammunition box behind the pilot, and three wheels. Its airframe and control surfaces render as voxels from the start.

## Airfield

Launch `./build/mine-flight --runway` for an offline start lined up on the 800 m paved runway at idle. The usual launch starts airborne. The HUD shows the bearing and distance to the airfield, which is southwest of the initial airborne position.

- **Taxi.** Increase throttle with **Shift** and use **Q / E** to steer the nose wheel. Hold **Space** to brake.
- **Take off.** Use full throttle and keep the airplane on the centerline. At about **140 km/h**, hold **S** to raise the nose. Release **S** once airborne and use the mouse or arrows to set a shallow climb.
- **Land.** Line up with the runway, aim for about **145 km/h** on final, and reduce the descent to around **2 m/s** just before touchdown. Raise the nose slightly, let the main wheels touch first, then cut throttle with **X** and hold **Space** to stop.

The flight model applies the lift and drag of every wing strip, body drag, and the thrust of each engine as forces and moments on a Jolt rigid body (see *How designs fly*). Fixed gear uses spring suspension and tire grip on terrain. Hard touchdowns can collapse the gear and leave the airframe to absorb the impact. In multiplayer, the host simulates terrain and ground handling, and pilots start airborne.

Gun rounds run at the same 120 Hz as aircraft physics, inherit both linear and muzzle-point angular velocity, and fall at 9.81 m/s². Every round sweeps through the voxels crossed during the step, including aircraft motion, so fast rounds can hit thin wings. A hit removes a small volume of aircraft structure, transfers the round's momentum and torque, and emits chips and sparks. Structural cuts affect lift, controls, engine power, mass, and detached fragments through the existing damage system. A hit on a fuel tank makes it leak, and 30% of them set it on fire. A burning tank keeps leaking and eats into itself and the structure around it, so it can reach the pilot, a wing root or an ammunition box. It goes out when it burns out (10–22 s), when the fuel runs out, or when the tank is gone. A round that hits an ammunition box sets it off with a chance equal to how full it is (a full box always, a half-full one half the time); fire and blasts always set it off. The rounds aboard are shared among the intact boxes by capacity, the blast radius is 0.25 m + 0.09 m × ∛rounds (about 1.2 m for 1,200), and those rounds leave the gun. An empty box only takes the hit. Blasts set off the boxes and ignite the tanks they reach. Any hit on the pilot ends the flight. The HUD shows **FUEL FIRE** while a tank burns. A detonation plays an explosion sound heard up to 1.4 km away, louder for bigger blasts. Fires, detonations and their sound replicate in multiplayer. Terrain strikes remove small 50 cm cells and refresh rendering and collision. Every third round is a tracer. Rounds stop at their first solid hit and expire after four seconds; this initial model has gravity without aerodynamic drag, penetration, or ricochets. The lead cue assumes the target maintains its current velocity. `WeaponDefinition` in `game/weapons/ballistics.h` holds muzzle offset and direction, projectile speed and mass, fire rate, lifetime, ammunition, and separate vehicle and terrain damage sizes. The aircraft gun preset lives in `game/flight/aircraft_weapon.h`.

Impacts progressively cut 10 cm voxels from the airplane. A clipped wingtip reduces lift on that side while the airplane continues flying; severing a spar releases the disconnected wing and its unsupported aileron as rigid debris. Engine damage reduces power in proportion to the engine voxels lost and allows gliding, and lost control surfaces reduce their respective control authority. After each damage commit the wing strips, mass, center of mass and inertia are recalculated from the surviving voxels, so lost area causes unequal lift. The HUD shows surviving wing area and engine health after damage. Ground contact crushes the airframe progressively (`game/flight/aircraft_crush.h`). Every physics step, the voxels about to touch terrain are grouped by contact face; each group can carry the crush load of the voxel columns it presents to the ground (engines 4 kN, ammunition boxes 1.5 kN, frame 1.8 kN, wing and stabilizer 0.9 kN per 10 cm column; movable surfaces carry 55% of their block's load). When stopping the approach needs more than that, the structure yields: only the crush load is applied, the rigid contact is disabled for the step, and voxels that end up inside the ground are removed. Energy is absorbed as force times crushed distance, so a 15 m/s nose-in dents the cowling, 30 m/s consumes the engine bay at roughly 40 g, and around 55–70 m/s consumes the airframe while the wings tear off. A wingtip touch has little effective mass and chips the tip while yawing the airplane. Gentle contacts (resting, belly sliding) are rigid with no rebound and 0.45 friction, and sliding abrades the skin. When less than 35% of the main airframe or 40% of total mass remains, the HUD shows **CRASHED** and controls stop, but the wreck stays physical. When fewer than 150 voxels remain attached, or the whole pilot is destroyed, the airplane breaks apart: large pieces become rigid wreckage, and the remainder scatters as colored 3D cubes (**DESTROYED**). Press **R** to restore the airplane and clear its debris.

Terrain impacts remove actual 50 cm voxels in a local region, with rounder cuts for steep impacts and elongated cuts for glancing impacts. Edits can leave roofs and cavities; nearby rendering and Jolt collision use the same edited geometry. Untouched terrain and distant LOD retain procedural height samples. Terrain edits survive chunk streaming and aircraft resets, until the flight scene is unloaded. Dirt and dust use particles; unsupported terrain collapse and material-specific fracture strengths are not implemented in this first version.

Voxel meshes merge coplanar exposed faces, and the surviving aircraft collider merges solid regions into boxes. Each damage commit creates at most eight rigid fragments, with 24 in total. Each fragment uses a compound of merged voxel boxes and has a 16-second lifetime. Extra fragments and fatal crashes use a separate pool of up to 65,536 individual cube particles, rendered with one instanced draw; the stock airplane contains 8,882 voxels. Cube debris has gravity, cached terrain bounce/settling, and a 5–8 second lifetime, without voxel-to-voxel rigid-body collisions. Restart clears both pools.

Crushing runs every physics step, but connectivity, fragments, meshes, mass and the aircraft collider are committed once per frame. Craters are carved at most every 0.12 seconds. Terrain collider and visual rebuilds after a crater run on workers, and the old collider stays active until its replacement is installed, at most one per frame. While a collider near the aircraft is older than the terrain, or a contact closes faster than 2.5 m/s, the crush model resolves the aircraft's terrain contacts instead of Jolt, so a stale or half-voxel-misaligned collider cannot stop the airplane rigidly. Debug builds optimize Jolt and the crash and particle hot paths while keeping debug symbols. Turn off `MINE_FLIGHT_OPTIMIZE_JOLT_IN_DEBUG` or `MINE_FLIGHT_OPTIMIZE_DESTRUCTION_IN_DEBUG` to step through the corresponding code without optimization. Physics runs at 120 Hz with at most eight substeps per update and drops excess catch-up time after a stall. Visual cube debris advances once per frame rather than once per physics substep.

In free camera, **WASD** moves, **Space / Left Ctrl** changes altitude, and **Left Shift** boosts. Launch `mine-flight --sandbox` to open the material and lighting demo. Jolt simulates the airplane and cube at 120 Hz against the same stepped terrain geometry used for rendering.

Press **F2** to switch between flight and the material/lighting sandbox. Switching creates a fresh scene. Press **F3** to toggle a terrain wireframe overlay. Gold lines mark chunk boundaries. Press **F5** to show the forces on your airplane:

- **Lift** (cyan) and **drag** (red) on every wing strip, magnified 4×, with body drag at the fuselage centroid.
- **Thrust** (orange) at each engine.
- **Weight** (yellow) at the center of gravity.
- **Gear loads** (blue) from the wheels in contact.
- **Net force** (white) and the **velocity** direction (green).

An arrow as long as the weight arrow (3 m) equals the airplane's weight. A panel lists lift, drag, thrust, weight, gear and net force, load factor, the pitch, roll and yaw moments about the center of gravity, angle of attack and sideslip. It works in the chase and free cameras (**F4**), so you can inspect the airplane from outside.

The terrain stores one height per column and meshes the surface and exposed sides. Broad, winding valleys run between mountain ranges, with cross-valleys opening lower passes through the ridges. High slopes turn rocky and the tallest summits carry snow. Each full-detail chunk covers 128 × 128 world units.

Terrain uses a quadtree with full detail within at least eight chunks of the camera and progressively larger, simpler tiles farther away. All levels keep horizontal column tops, vertical sides, and flat face normals, preserving the blocky mountain style. Each level doubles the column width; no smooth height ramps are generated. Detail bands advance in eight-chunk steps. The default horizon is 64 chunks (8,192 world units), configured by `TerrainLod::viewRadius` in `game/terrain/terrain_lod.h`; `detailRadius` controls the full-detail area. Fog follows the horizon, and the flight camera's far plane is twice that distance. Tile alignment can extend a detail band or the horizon beyond its minimum radius.

| Level | Tile width | Surface sample spacing |
| --- | --- | --- |
| 0 | 128 units | 4-unit stepped columns, including exposed sides |
| 1 | 256 units | 8-unit columns |
| 2 | 512 units | 16-unit columns |
| 3 | 1,024 units | 32-unit columns |
| 4 | 2,048 units | 64-unit columns |

A background worker builds coarse coverage first, then refines toward the camera. The render thread uploads at most 12 tiles and about 2 MiB per frame (one oversized tile can exceed the byte budget). A resident parent stays visible until its children cover the whole tile; old children can cover a coarsening tile while its parent loads. Vertical boundary walls hide gaps between column sizes. Transitions replace geometry without morphing, so some detail popping remains. An extra cache retains recently used tiles within a budget based on the current plan.

The engine frustum-culls submitted tiles. Levels 2–4 receive sunlight but do not cast shadows. Physics continues to build full-resolution terrain only near dynamic bodies. Craters refresh resident detailed meshes immediately and invalidate distant tiles for background rebuilding; stale in-flight meshes are retried. Distant columns approximate small edits and do not reproduce caves or overhangs. `TerrainStreamer::stats()` exposes resident/pending tile counts, visible counts by level, and submitted triangle counts. **F3** shows the actual LOD geometry and gold tile boundaries.

The project requires CMake 3.28 or newer. CMake fetches pinned EnTT 4.0.0 and Jolt Physics 5.7.0 source archives on the first build.

## Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel
./build/mine-flight
./build/mine-flight --runway
./build/mine-flight --sandbox
ctest --test-dir build --output-on-failure
```

Launching Mine Flight opens the main menu. Choose **Play offline**, **Host game**, or **Join server** with the mouse or keyboard. Press **F1** during flight to return to the menu.

The executable stays in the build directory. Shaders and textures are copied into the engine and game build directories; their paths are configured at build time, so launching from another working directory also works.

For a relocatable build, configure with `-DMINE_FLIGHT_RUNTIME_ASSET_ROOT=.`. Ship the executables with `engine/shaders` and `game/shaders`, `game/textures`, and `game/audio` from the build directory. Run the client with that bundle as its working directory.

## Capture an FPS drop

Use a Release build for a gameplay capture. In PowerShell from the project root:

```powershell
$env:MINE_FLIGHT_FRAME_TRACE = "$PWD\impact-frames.csv"
.\build\Release\mine-flight.exe
Remove-Item Env:MINE_FLIGHT_FRAME_TRACE
```

Fly normally for a few seconds, reproduce the hit, let the particles clear, then close the game to finish the CSV. Use a different filename for each capture. On Linux, set the same variable when launching the game, for example `MINE_FLIGHT_FRAME_TRACE=impact-frames.csv ./build/mine-flight`.

Sort by `frame_ms` and use `impacts`, `sprites`, and `voxels` to locate the hit and the following frames. CPU times cover physics, aircraft damage, terrain carving and streaming, particle simulation, render submission, and swapping. Some columns are nested, so adding them would double-count work. GPU times are recorded separately for the scene and its particle pass. A blank GPU cell means the timestamp result was unavailable. A long swap can include waiting for earlier GPU work or presentation.

## Multiplayer

Choose **Host game**, enter a UDP port, and select **Start hosting**. On the other machine, choose **Join server**, enter the host's IPv4 address and port, and select **Connect**. While connecting, press **Esc** and select **Disconnect** to return to the main menu. The default port is UDP **42420**.

You can also skip the menu to start a player-hosted game, or run a dedicated server without a window:

```sh
./build/mine-flight --host
./build/mine-flight-server
```

Use one of the two commands above, then join from another instance:

```sh
./build/mine-flight --join 127.0.0.1
```

Use `127.0.0.1` on the same machine and the host machine's IPv4 address on a LAN. The
default port is UDP **42420**. To use another port, append it to both the host or
server command and the join command. The host or server needs to accept inbound
UDP on that port.

Sessions support up to eight pilots, including the host in a player-hosted game.
The host or dedicated server simulates every aircraft. Joining clients send
controls and interpolate the aircraft poses they receive. Press **R** to reload
in flight or reset your own aircraft after a crash. The window title shows the connection state, and **F2** leaves
the session for the sandbox.

The host or dedicated server runs the AI patrol, simulates all gun rounds, and
decides aircraft damage and terrain cuts. Use **Left mouse button** to fire and
**Middle mouse button** to designate a target for the ballistic lead cue.
Aircraft damage, bullet cuts, and crash craters catch up after packet loss and
are sent to pilots who join mid-session. The title shows when terrain history is
still syncing. A pilot reset restores their aircraft and ammunition while terrain
edits persist for the session.

Clients render gun flashes, tracers, impacts, and voxel chips. Large rigid wreckage
is simulated on the host or dedicated server. All players should run the same
game build. With `MINE_FLIGHT_RENDER_TESTS=ON`, the `multiplayer` test exercises
both modes over localhost, including dropped edit packets and late joins.

## Flight audio

The aircraft engine follows simulated power, and wind grows louder with airspeed
in the chase camera. Other aircraft, gunfire, and impacts are positioned relative
to the active camera. The clips are synthesized WAV files in `game/assets/audio/`.
In multiplayer, each graphical client plays audio from aircraft state and
gameplay events. The dedicated server runs without opening an audio device.

## Repository layout

```text
engine/
  entry_point.cpp    Shared executable entry point
  game.h             Game startup configuration contract
  application.*      Window/renderer lifecycle and scene execution
  scene/             Scene interface, scene manager, and environment settings
  platform/          Window and input
  net/               Standalone IPv4 UDP transport
  audio/             Standalone sound playback and spatial mixing
  rendering/         Renderer, cameras, OBJ geometry loading, materials, and OpenGL resources
  ui/                UI canvas, hit testing, click tracking, and bitmap text
  particles/         Reusable particle simulation, billboard and instanced cube rendering
  ecs/               Shared entity components
  physics/           Rigid bodies, static mesh colliders, and impact reporting
  voxel/             CPU voxel volumes, surface meshing, and collision box merging
  assets/shaders/    Shared shadow shaders
game/
  game.cpp           Startup settings, scene registration, and initial scene selection
  scenes/            Main menu, flight, aircraft editor, and material/lighting sandbox scenes
  editor/            Aircraft workshop, section panels, viewport, gizmos, and editing tools
  flight/            World simulation, aircraft parts, controls, camera, crash handling, and HUD
  net/               Multiplayer protocol, replication, and dedicated server entry point
  terrain/           Generation, streaming, and terrain collision management
  effects/           Impact particles
  assets/            Game shaders and textures
cmake/               Third-party dependency configuration
tests/               Physics, lighting, and optional OpenGL rendering checks
vendor/              Bundled GLAD and stb headers/source
```

On Linux the window opens on Wayland whenever a Wayland compositor is reachable, even if `XDG_SESSION_TYPE` says otherwise, and falls back to X11 when it is not (`Window::initializePlatform` in `engine/platform/window.cpp`). Configure with `-DMINE_FLIGHT_PLATFORM=x11` to run on X11 (XWayland under a Wayland session) or `-DMINE_FLIGHT_PLATFORM=wayland` to insist on Wayland, for example `cmake -B build -DMINE_FLIGHT_PLATFORM=x11`; `auto` is the default. If the chosen backend cannot open, the game tries the other. Building needs the Wayland development packages (`libwayland-dev`, `libxkbcommon-dev`, `wayland-protocols`) as well as the X11 ones.

The `mine-flight` executable links `engine-entry`, which provides `main`, and `mine-flight-game`, which contains the game scenes and systems. Both use the `engine` static library. Tests and tools can link `engine` directly with their own entry points. Dependencies flow from game to engine to third-party libraries. The engine's include paths exclude the game directory, and it does not depend on game types or game assets. Headers stay beside their implementations.

Consumers can add `engine/net` as a CMake subdirectory and link `engine-net` for
nonblocking UDP sockets and IPv4 endpoints. The target builds independently of
`engine` and its graphics dependencies. MineFlight uses it for both multiplayer
modes. The session protocol and replication rules live in `game/net/`.

The standalone `engine-audio` target wraps miniaudio for loading clips, playing
one-shots and loops, and positioning voices around a listener. MineFlight wires
playback to its flight scene and uses the mixer without an audio device in tests.

Game rules belong in `game/`: aircraft controls and forces, camera behavior, terrain generation, crater behavior, and crash effects. `TerrainCollision` chooses nearby terrain chunks, uploads their geometry through the engine's static-mesh API, and refreshes colliders after craters. Physics owns the underlying bodies and removes them when their entities are destroyed. Keep `TerrainCollision` scoped inside the lifetimes of its registry, physics world, and terrain.

Build only the engine with `cmake --build build --target engine`. Set `-DBUILD_TESTING=OFF` at configure time to omit the headless tests.

## ECS lighting

`engine/ecs/components.h` defines `DirectionalLightComponent`, `PointLightComponent`, and `SpotLightComponent`. Point, spot, and directional lights require `Transform`: position locates point and spot lights, rotation aims directional and spot lights along local -Z, and a directional light's position centers its shadow volume. Colors are linear RGB light contributions and can exceed 1 for brighter lights.

```cpp
const auto lamp = entities.create();
entities.emplace<Transform>(lamp, Transform{{0, 5, 0}});
entities.emplace<PointLightComponent>(lamp, glm::vec3{1.0f, 0.8f, 0.6f}, 15.0f);
// The engine collects scene lights automatically each frame.
```

`collectSceneLighting` reads current component and transform values each frame. The current material renderer supports one directional, one point, and one spot light; extraction reports an error for duplicates, missing transforms, or invalid shadow settings. Missing light types contribute zero illumination. The sandbox creates its lights as entities. The flight scene stores its sun in ECS, using its terrain shader and camera-following sun shadow volume. Ambient lighting belongs to the scene environment.

## Scenes and environment

Game scenes derive from `engine/scene/scene.h`. `Scene` owns an entity registry, a perspective camera, and a `SceneEnvironment`, exposes `registry()`, `camera()`, and `environment()` for editing, and defines `update(const SceneUpdate&)`. Scenes configure and update state; the engine renders them automatically. The engine's `Application` owns the window, renderer, timing, event polling, and scene execution. The engine entry point calls the game-provided `configureGame(arguments)` hook, creates `Application`, registers the game's scene factories, requests the initial scene, and enters the loop. The engine's `SceneManager` owns the active scene. Factories construct scenes lazily with a current OpenGL context; the active scene is released before the context closes, including when an update, render, or transition throws. `status()` supplies a window title and `capturesCursor()` selects mouse capture behavior. Frame updates include timing, input, cursor capture state, logical window dimensions, and a reference to the scene manager; the engine builds the rendering view from the scene camera and framebuffer dimensions.

Configure global lighting, sky, and fog in each scene's constructor:

```cpp
environment().ambientLight = {0.22f, 0.24f, 0.27f};
environment().sky.color = {0.62f, 0.76f, 0.87f};
environment().fog = {true, environment().sky.color, 700.0f, 1280.0f};
```

A sky can use a solid color, a procedural gradient, or a cubemap. Flight sets `environment().sky.gradient` to shade between `sky.color` at the horizon and a configurable zenith color. The scene's directional light positions the sun and its glow. To use a cubemap, construct `TextureCube` with six equally sized square image paths in +X, -X, +Y, -Y, +Z, -Z order, then assign it to `environment().sky.skybox`. Cubemap loading preserves image row order, and its rotation is specified in radians. The gradient and cubemap follow camera rotation, ignore camera translation, and leave the depth buffer available for world geometry. Both support configurable intensity. Textures require a current OpenGL context during creation and destruction.

`Application` calls `Renderer::renderScene(scene, width, height)`. The engine collects meshes and lights from the scene registry, obtains its camera and environment, and runs the standard sky, shadow, and material passes. `Renderer::beginScene` clears the frame and draws the selected sky. The lower-level render-queue overload remains available for specialized tools and tests. Dedicated effect passes can use `applyEnvironment` on a compatible active shader for ambient light and fog uniforms. Distance fog uses horizontal distance from the camera. `FogSettings::height` adds haze whose density falls with altitude. Shaders using `atmosphere.glsl` match the haze to the sky gradient when one is active and use `fog.color` with other backgrounds. Fog is disabled by default.

The optional rendering checks require a display and OpenGL 3.3:

```sh
cmake -S . -B build -DMINE_FLIGHT_RENDER_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

## Entry point and scene changes

`game/game.cpp` implements `configureGame(std::span<const std::string_view>)`, returning window settings, an initial scene ID, and a registration callback. The game provides no `main`. Its registration callback associates scene IDs with lazy factories:

```cpp
scenes.registerScene("flight", [] { return std::make_unique<FlightScene>(); });
scenes.registerScene("sandbox", [] { return std::make_unique<SandboxScene>(); });
```

A scene requests a transition from its update using the manager supplied in `SceneUpdate`:

```cpp
frame.scenes.requestScene("sandbox");
```

The current scene finishes the frame, then `Application` applies the pending change before the next update. The last request in a frame wins; selecting the already active scene is a no-op. Unknown IDs, duplicate registrations, and invalid factories report errors. If construction of the replacement fails, the manager leaves the previous scene intact; an exception escaping the application loop shuts it down and releases the active scene.

`onEnter()` runs when a scene becomes active, and `onExit() noexcept` runs before it is unloaded. Each switch constructs a new scene and discards the old registry and environment, so returning to flight starts a new world. The application resets scene elapsed time, applies the new cursor policy, and refreshes the title on transition. `SceneManager::applyPendingChange()` is an engine loop operation and must only be called between frames. `clear()` unloads the current scene and cancels pending requests while retaining registered factories.

## Meshes, materials, and rendering

`loadObj` in `engine/rendering/obj_geometry.h` reads mesh positions, texture coordinates, normals, triangles, and material references on the CPU. Consumers can upload the geometry through `Mesh` or voxelize closed solids through the engine's `VoxelGrid`. Mine Flight maps the OBJ material names to aircraft finishes and supplies the prefab dimensions and power ratings.

`MeshRenderer` components hold a shared mesh, a shared material, visibility, and a shadow-casting flag. `Material` owns references to its shader and optional diffuse/specular maps, plus its tint. Materials may share the same shader while keeping different surface parameters. Vertex-colored materials need no textures; shaders declaring texture samplers require both maps. `Shader` is noncopyable so sharing a material never copies an OpenGL program handle.

`Transform` supplies position, rotation, and scale. With a `Parent` component, these values are local to the parent; otherwise they are world coordinates. The engine calls `collectRenderItems` to combine that hierarchy and append visible mesh entities to its render queue. Missing resources, invalid parents, and hierarchy cycles are reported. Parented lights use the same hierarchy.

```cpp
auto material = std::make_shared<Material>(sharedShader);
material->tint = {1.0f, 0.8f, 0.6f};
const auto entity = registry().create();
registry().emplace<Transform>(entity);
registry().emplace<MeshRenderer>(entity, sharedMesh, material);

// Set up the engine-owned camera. Application handles drawing the scene.
camera().lookAt({0, 2, 5}, {0, 0, 0});
```

The renderer selects each item's material and supplies standard camera, lighting, and environment uniforms when the shader declares them. Mesh shaders use position at attribute 0 and a `model` matrix. Both scenes use this path. Terrain streaming submits bounded chunk meshes into the same queue; the renderer culls them separately against the camera and shadow volumes. It also owns shadow shaders, maps, cache invalidation, and the optional wireframe overlay pass. Directional-light components configure shadow resolution, depth extent, texel snapping, and polygon offset. Mesh identities and transforms keep cached shadows correct when geometry is replaced or objects move.

`FlightScene` configures the environment and sunlight and coordinates `FlightWorld`, `FlightControls`, `FlightCamera`, and the HUD. `FlightCamera` updates the engine-owned scene camera; neither game scene implements a `render()` function or owns a frame render queue. `FlightWorld` sets up the local aircraft, multiplayer aircraft, and AI patrol. The shared `World` owns terrain streaming and collision, fixed-step physics, registered vehicles, and impact effects. A new vehicle can implement `VehicleInstance` for its movement and damage, then register with `World::addVehicle` and optionally supply a `WeaponDefinition` with its own muzzle offset, direction, and projectile settings. `AircraftInstance` creates the airframe, wings, and four control surfaces as mesh-renderer entities; animation updates their transforms. Damage replaces affected part meshes, updates the retained body, and creates independent voxel-fragment entities; reset restores the original geometry. `AircraftStructure` owns voxel cuts, connectivity, and surviving flight-surface metrics. `AircraftCrush` decides each step whether ground contact holds or crushes the structure. `World` turns terrain impacts reported by vehicles into craters and particles. The renderer has no aircraft-specific branches. The HUD contains only flight-specific layout and telemetry and builds an engine UI canvas. Impact particles are a game emission preset over the engine particle system; the engine discovers and draws their emitter component automatically.

## Additional render sources and passes

Normal game scenes need no rendering override. The engine always collects their visible `MeshRenderer` entities and lights. For specialized data such as streamed terrain, register an extra geometry source during scene setup:

```cpp
addRenderSource([this](RenderQueue& queue) {
    world_.submitTerrain(queue, showWireframe_);
});
```

Extra sources append geometry only; they do not collect the registry again or execute the frame. Register low-level custom effects with `addEffectPass` and low-level custom overlays with `addOverlayPass`. Normal text and shape interfaces use `addUiLayer` and the engine UI canvas. These callbacks receive a `RenderView` containing framebuffer dimensions, projection, view, and camera position. `view.viewProjection()` supplies the combined matrix. Register callbacks before frame rendering starts, while their scene-owned dependencies are alive.

The engine executes ECS collection, additional geometry sources, the standard scene render, particle emitters, custom effect passes, UI layers, and custom overlay passes in that order. Effects start with depth testing and alpha blending enabled and depth writes disabled. Overlays start with depth testing and writes disabled and alpha blending enabled. The engine restores the ordinary world rendering state and releases borrowed queue references after the frame, including when a callback throws. The game supplies particle presets and HUD content; the engine owns their simulation/drawing primitives and schedules rendering.

## UI and text

`engine/ui` provides a CPU-side `UiCanvas`, a built-in 5x7 monospace bitmap font, and a batched GPU renderer. It supports triangles, framed rectangles, thick lines, outlines, circles, text measurement, and multiline ASCII text. `UiRect` provides hit testing and `UiClick` tracks whether a press and release belong to the same control. Games supply screen layouts, focus rules, and actions.

Register a UI layer during scene setup (include `ui/ui_canvas.h` when using its methods):

```cpp
addUiLayer([](UiCanvas& ui, const RenderView&) {
    ui.rectangle({12, 12}, {180, 40}, {0, 0, 0, 0.5f});
    ui.text({20, 20}, "Hello", 2.0f, {1, 1, 1, 1});
});
```

Each layer starts with an empty canvas in framebuffer-pixel units, with the origin at the top left. `ui.setSize({800, 600})` selects a logical resolution for that layer, which the engine scales to the viewport. The next layer gets its own fresh size and geometry. Projection uses the reusable `OrthographicCamera` in `engine/rendering`; its top/bottom bounds support both ordinary world coordinates and a downward UI Y axis. UI is rendered after particles/effects with alpha blending and without depth testing/writes. The game performs no text shader, vertex-buffer, or draw-call management.

## Particle systems

`engine/particles/ParticleSystem` owns a bounded world-space particle pool with burst emission, delays, lifetimes, acceleration, exponential drag, size changes, alpha fades, and optional heightfield bounce/friction/settling. Overflow discards the oldest particles. Particle appearances include discs, procedural clouds, billboard debris, and 3D voxel cubes. Systems use no GPU resources and can be simulated without a display.

```cpp
auto particles = std::make_shared<ParticleSystem>(512);
registry().emplace<ParticleEmitter>(registry().create(), particles);
ParticleSpawn spark;
spark.position = {0, 3, 0};
spark.velocity = {0, 2, 0};
spark.color = {1, 0.6f, 0.1f, 1};
particles->emit(spark);
// Advance from the game's chosen simulation clock:
particles->update(frame.deltaSeconds);
```

A height sampler can be passed to `update` for collisions; collision-enabled particles use their configured restitution, friction, and settling thresholds. The game chooses whether to advance at a fixed physics timestep or a frame timestep. `ParticleEmitter` makes a system visible to the engine; it needs no `Transform` because particle positions are already in world space. The renderer draws opaque voxel cubes first with depth writes and one instanced cube draw, then combines visible billboard emitters, sorts their sprites back to front, and draws instanced billboards with world depth testing and no depth writes. Expiring cubes shrink to avoid a large transparent sorting pass. UI and particle renderers preserve depth, blend, and culling state when used directly.

The game's `ImpactParticles` now chooses dirt/dust counts, launch velocities, colors, and motion/fade parameters and supplies its terrain height query. It owns no shaders or GPU buffers. Particle and UI shaders live under engine assets.
