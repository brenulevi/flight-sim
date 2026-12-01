# MineFlight

MineFlight starts in the air in a single-engine airplane.

- **Mouse** or **arrow keys** to aim the flight path. The amber ring marks your aim, the green cross marks the airplane's nose, and the small green circle with wings marks the actual flight path.
- **W** pitches the nose down. **S** pitches it up. Hold **A / D** to roll continuously left or right. Full bank assist resumes when you release the roll key. While any of these keys is held, the aim marker follows the airplane's nose. Mouse and arrow-key aim resume from the nose direction at release.
- **Shift / Ctrl** increases or decreases throttle. **X** cuts throttle to idle.
- **R** to restart in the air above your current location. **V** switches between the airplane and the free camera.
- **Esc** releases the mouse. **Left-click** in the window to capture it again.

The Hornet-inspired HUD shows heading across the top, airspeed in km/h on the left, and altitude above terrain in meters on the right. The pitch ladder follows the world horizon, and the bank scale below it shows roll. Throttle, vertical speed, angle of attack, and load factor are also displayed. A red aim ring and **STALL** indicate that the critical angle of attack has been exceeded. Aim lower to reduce angle of attack and add power to recover speed.

The flight model applies lift, induced and parasitic drag, side force, propeller thrust, and three-axis moments to a Jolt rigid body. It uses coefficients tuned for a generic light airplane. The simulation starts airborne and uses the airframe for ground contact.

A hard terrain impact cuts the engine, breaks off the wings, and throws up dirt and dust. The fuselage and wings can bounce and tumble as separate rigid bodies. Steep impacts dig deeper, rounder craters. Glancing impacts gouge the ground in the direction of travel and pile soil along the rim. The terrain collision shape follows the crater, and dirt clods bounce off the changed surface. Press **R** to fly again. Craters remain until you exit.

In free camera, **WASD** moves, **Space / Left Ctrl** changes altitude, **Left Shift** boosts, and **R** drops the rigid-body cube. Launch `mine-flight --sandbox` to open the material and lighting demo. Jolt simulates the airplane and cube at 120 Hz against the same stepped terrain geometry used for rendering.

Press **F3** to toggle a terrain wireframe overlay. Gold lines mark chunk boundaries.

The terrain stores one height per column and meshes the surface and exposed sides. Broad, winding valleys run between mountain ranges, with cross-valleys opening lower passes through the ridges. High slopes turn rocky and the tallest summits carry snow. Each chunk covers 128 × 128 world units. A background worker builds nearby chunks, and the render thread uploads up to three per frame and skips chunks outside the camera frustum.

The project requires CMake 3.28 or newer. CMake fetches pinned EnTT 4.0.0 and Jolt Physics 5.7.0 source archives on the first build.
