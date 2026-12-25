# Gear Generator gear-gen

[繁體中文](README.md) · [English](README.en.md) · [日本語](README.ja.md) · [한국어](README.ko.md)

> The program's interface is in Traditional Chinese. This page gives the on-screen Chinese label in parentheses where you need it.

A gear generator written in native Rust. It produces involute gears, racks, worms and worm wheels, bevel gears, helical-groove cams driven through rollers, and strain wave gears. Set the parameters in a window with illustrated diagrams and output **STEP** (solids with exact surfaces for CAD) or **STL** (meshes for 3D printing). The same program is also an MCP server that AI agents can use directly, and it has a command line.

![Main window](docs/images/gui.png)

| External gear | External gear pair | Internal gear pair | Planetary gear set |
|:---:|:---:|:---:|:---:|
| ![External gear](docs/images/single.png) | ![External gear pair](docs/images/pair.png) | ![Internal gear pair](docs/images/internal.png) | ![Planetary gear set](docs/images/planetary.png) |

| Rack and pinion | Worm and worm wheel | Bevel gear pair | Roller cam set |
|:---:|:---:|:---:|:---:|
| ![Rack and pinion](docs/images/rack_pinion.png) | ![Worm and worm wheel](docs/images/worm.png) | ![Bevel gear pair](docs/images/bevel.png) | ![Roller cam set](docs/images/roller_cam.png) |

| Strain wave gear set | Strain Wave Lite set |
|:---:|:---:|
| ![Strain wave gear set](docs/images/strain_wave.png) | ![Strain Wave Lite set](docs/images/strain_wave_lite.png) |

## Settings

| Item | Contents |
|---|---|
| Tooth type | Spur, helical (left or right hand) and herringbone gears; bevel gears have straight or spiral teeth |
| Design method | **Tooth count mode**: enter the tooth counts and the center distance is calculated. **Center distance mode**: enter the center distance and ratio, and the tooth counts and profile shifts are calculated |
| Tooth profile | Involute with a default pressure angle of 20°; module, profile shift, backlash, and coefficients for addendum, dedendum and root fillet |
| Thickness | One thickness (face width) shared by the whole set; individual gears can use their own |
| Chamfer | Enabled separately for the left and right faces; on the tooth tips only or along the edge of the whole tooth profile, with adjustable size |
| Shoulders | Left and right shoulders enabled separately, each with its own diameter and thickness |
| Stepped shafts | Shafts integral with the gear can be added on both sides, with any number of steps, each with its own diameter and length |
| Bore | Round, square or hexagonal; through, or blind from either end |
| Radial set screw holes | In the left shoulder, right shoulder or both, 1 or 2 per side, with adjustable diameter and angle between them |
| Spokes | External gears can be hollowed out between hub and rim, leaving only spokes; count, width, thickness, position, hub diameter, rim thickness and fillets are adjustable |
| Planet carrier | Holds the planets on pins or in holes; plate diameter, plate thickness, gap, pins or holes, center bore and stepped output shaft are adjustable |
| Rack | Length set by tooth count or entered directly, adjustable total height; the left and right sides of the lower half can each have a shoulder, a recess or no change, with adjustable height and depth |
| Worm and worm wheel | Number of starts, pitch diameter and threaded length of the worm; the wheel can be throated to wrap around the worm, or cylindrical |
| Bevel gears | Angle between the shafts (not limited to 90°), straight or spiral teeth, profile shift, back thickness |
| Roller cam | Number, pitch circle, diameter, width and stud diameter of the rollers; starts, hand, outside diameter, length and engagement depth of the cam; diameter, thickness and bolt holes of the roller disc; backlash can be zero |
| Strain wave gear | Tooth count, inside diameter, wall thickness, length and bottom shape (cup, hat or tube) of the flexspline; circular spline; elliptical wave generator and flexible bearing; S-shaped or involute teeth |
| Strain Wave Lite | Flexspline and circular spline as above; the wave generator is an arm that carries two ordinary ball bearings inside the flexspline |
| Flexspline shoulder | For both kinds of strain wave gear, the output face of the flexspline can have a bearing shoulder and a spacer ring, with dimensions matched automatically to standard bearings |
| Output | STEP (AP214, an assembly for gear sets) or binary STL; the whole set in one file or each part in its own file; for strain wave gears, the flexspline can be output on its own in its true round shape |

Module, tooth counts, thickness and all lengths have no upper limit other than the computer's memory; see [Size limits](#size-limits).

The program automatically calculates the center distance, internal gear tooth count and profile shift, planet positions, rack travel, cone angles and mounting distances of bevel gears, pressure angle and shaft height of the roller cam, number of teeth in contact and flexspline strain of strain wave gears, and the correct hand of each part. For gears with parallel shafts and for racks, it also turns the meshing profiles through one full tooth pitch to check for interference.

## Sharing the program

Just give the other person the single file `gear-gen-gui.exe`. No installation or other files are needed, and it contains both the window and the MCP server for AI agents.

- It requires 64-bit Windows 10 or 11 and runs without a dedicated graphics card. If the graphics card is interrupted, for example when a laptop sleeps or a driver is updated, the window reopens automatically and keeps all your settings.
- If the window does not display correctly, set the environment variable `WGPU_BACKEND` to `vulkan` or `gl` to use another graphics interface.
- The program is not digitally signed. When it is first run after being downloaded, Windows SmartScreen may block it with a warning; expand the details to run it anyway. If Smart App Control is on, unsigned programs are blocked.

## Building

Requires [Rust](https://rustup.rs) 1.96 or later. On Windows, the C++ tools from Visual Studio Build Tools are also required.

```powershell
cargo build --release
```

This produces two executables in `target\release`. They have the same contents, and each can be copied elsewhere and used on its own:

| File | Purpose |
|---|---|
| `gear-gen-gui.exe` | Double-click to open the window, without a console; can also serve as the MCP server. This is the file to share |
| `gear-gen.exe` | Command line in a terminal; also opens the window when run without arguments |

## Using the window

1. Choose the gear type.
2. Choose the tooth type (spur, helical or herringbone; straight or spiral for bevel gears) and set shared parameters such as module and thickness. The roller cam has no teeth, so set the number of rollers, cam starts, pitch circle, backlash and hand instead. For strain wave gears, set the tooth profile, module, flexspline tooth count, face width and backlash.
3. For gear sets, choose tooth count mode or center distance mode and enter its values. For bevel gears, enter tooth counts and shaft angle. For strain wave gears, only the flexspline tooth count is needed.
4. Use the tabs to switch between parts and set profile shift, individual thickness, chamfers, bore, shoulders, shafts and set screw holes, plus spokes for external gears. Racks, planet carriers, worms, worm wheels, bevel gears, roller cams and strain wave gears have fields of their own.
5. Choose STEP or STL and click "Export" (匯出).

When the mouse is over a field on the left, the diagram on the right marks the corresponding dimension. In the 3D preview, use the left button to rotate, the right button to pan, the wheel to zoom and a double-click to reset. Results are listed at the bottom center: `⚠` marks a problem to resolve, and `ⓘ` an adjustment the program made automatically to avoid interference.

Very large models are not generated while you type. The window first lists the dimensions and the memory required, and generation starts only when you click "Generate model" (產生模型).

The JSON files used by "Save parameters" (儲存參數) and "Open parameters" (開啟參數) have the same format as those used by the command line and AI agents.

### Tooth count mode and center distance mode

![Center distance mode](docs/images/center-distance.png)

- **Tooth count mode** (齒數模式): enter the tooth counts of the two gears (sun and planet for a planetary set) and the profile shift if needed. The program calculates the center distance and ratio.
- **Center distance mode** (中心距模式): enter the center distance and ratio. The program tries different tooth count combinations, then uses profile shift to match the center distance exactly, avoiding undercut, pointed teeth, interference and low contact ratio as far as possible. For planets it also prefers tooth counts that allow equal spacing. A warning appears when these cannot be avoided. Tooth counts are whole numbers, so the actual ratio may differ slightly from the value entered; the screen lists the numbers used.
- In center distance mode you can also choose "Custom tooth counts" (自訂齒數): you decide the tooth counts, and the program only adjusts the profile shift and shows the range of center distances those counts can achieve.
- For a worm and wheel in center distance mode, the number of starts is the value you enter, and the program chooses the wheel tooth count, profile shift and worm pitch diameter. You can also specify the worm pitch diameter yourself.
- Bevel gear shafts intersect and have no center distance, so these modes do not apply; enter the tooth counts and shaft angle directly. The roller cam does not have them either, and its center distance can be automatic or entered. All parts of a strain wave gear share one axis, so there is no center distance.
- Each mode keeps its own numbers, and you can switch at any time; only "Custom tooth counts" shares its counts with tooth count mode. "Copy to tooth count mode" (帶入齒數模式) copies the calculated tooth counts and profile shifts to tooth count mode for further fine-tuning.

### Chamfers

| Tooth tips | Whole tooth profile |
|:---:|:---:|
| ![Tip chamfer](docs/images/chamfer_tip.png) | ![Chamfer along the whole profile](docs/images/chamfer_profile.png) |

Every part has "Left face chamfer" (左面導角) and "Right face chamfer" (右面導角), and you can choose one or both. After enabling a chamfer, choose its extent:

- **Tooth tips** (齒頂): only the tip edges are chamfered, the same result as chamfering the outside diameter on a lathe.
- **Whole tooth profile** (整圈齒形): the edges of the tips, flanks and roots are all chamfered.

Chamfers are at 45°. The maximum available for the part is shown next to size C. Worms and throated worm wheels have only tip chamfers, bevel gears and strain wave gears have none, and the roller cam has chamfers only at the ends of the rollers.

### Stepped shafts and bore

![Stepped shaft](docs/images/shaft.png)

- Enable "Left shaft" (左軸) or "Right shaft" (右軸) to add a shaft integral with the gear. Click "＋ Add step" (＋ 加一段) for more steps, enter a diameter and length for each, and click "×" to remove one. Steps are placed outward from the gear face, or from the shoulder if there is one on that side.
- The bore goes through the whole part by default. Turn off "Through" (貫穿) to enter a depth and choose whether it starts from the left or right end.
- Shafts can be added to external gears, pinions, sun gears, planets, worms, worm wheels, bevel gears, cams, roller discs, wave generators and arms. A cup-type flexspline can have a shaft on its output side.

### Spokes

| As thick as the gear | Thinner than the gear |
|:---:|:---:|
| ![Spokes as thick as the gear](docs/images/spokes.png) | ![Spokes thinner than the gear](docs/images/spokes_thin.png) |

"Spokes" (輪輻) can be enabled for external gears, pinions, large gears, sun gears and planets to hollow out the space between hub and rim. Apart from the count, every dimension can be entered by hand. Those marked "Automatic" (自動) are chosen by the program, with the value used shown alongside.

- **Number of spokes Na**: 2–100, evenly spaced. The first points to +X, the same direction as the first set screw hole.
- **Spoke width Wa**: the width seen from the face, constant along the spoke. "Automatic" is about 0.45 times the maximum width.
- **Spoke thickness Ta**: the thickness along the axis. "Automatic" is the same as the gear.
- **Position**: available when the spokes are thinner than the gear. Choose "Top" (貼上面, flush with the right face, +Z), "Centered" (置中), "Bottom" (貼下面, flush with the left face, z = 0) or "Offset" (偏移), where you enter the distance Oa from the middle of the face width, positive toward the top and negative toward the bottom. Top and bottom refer to the gear lying flat with its left face down.
- **Hub diameter Dn**: the diameter of the solid center, which must be larger than the bore, shoulders and first shaft step.
- **Rim thickness E**: the thickness from the root circle to the spokes. "Automatic" is 3 modules, or less when space is short. Below 1.2 times the tooth height, the program warns you that the teeth will be weaker at the root.
- **Spoke fillet R**: the fillets where the spokes meet the hub and the rim.

Internal gears, worm wheels, bevel gears and other parts have no spokes.

### Planet carrier

![Planet carrier](docs/images/carrier.png)

Enable "Generate carrier" (產生行星架) on the "Carrier" (行星架) tab. Every dimension can be entered by hand, and those marked "Automatic" are chosen by the program:

| Field | Contents |
|---|---|
| Position | The plate is on the left or right side of the planets, with the output shaft facing outward |
| Plate diameter, plate thickness, gap | The gap is the axial distance from the planets (including shoulders) to the plate |
| Planet mounting | "Pin" (軸銷) is integral with the plate; "Hole" (孔) is a through hole for a separate pin, a screw or the planet's own shaft |
| Pin diameter and length, or hole diameter | In automatic mode, a pin is 0.2 mm smaller than the planet's bore (10% smaller for bores of 2 mm or less) and reaches the far end of the planet; a hole is the same size as the bore, or 0.2 mm larger than the shaft when the planet has a shaft on this side |
| Center bore | Round, square or hexagonal; through or blind |
| Output shaft | Any number of steps, each with its own diameter and length |

A warning appears in the results when the sun gear's shaft touches the carrier, or when a shoulder or shaft touches another part.

### Rack and pinion

![Rack and pinion](docs/images/rack.png)

- **Length**: with "By tooth count" (依齒數), the length is exactly tooth count × pitch, so the pitch stays continuous when racks are joined end to end. With "Custom length" (自訂長度), enter the length in mm. Teeth are arranged from the middle toward both ends, where they may be incomplete, and the number of complete teeth is shown alongside.
- **Total height**: from the bottom to the tooth tips. "Automatic" leaves 3 modules of material below the roots.
- **Left and right sides of the lower half**: choose "None" (無), "Shoulder" (肩部, extending beyond the face width for clamping or a wider base) or "Recess" (凹入, set back from the face width) for each side, then set the height from the bottom and the depth of the extension or recess.
- **Center distance**: from the pinion axis to the pitch line of the rack. The results also list the distance from the axis to the bottom and the rack travel per pinion revolution. In center distance mode, just enter the center distance and the program chooses the pinion's tooth count and profile shift.

| Shoulders on both sides | Recesses on both sides |
|:---:|:---:|
| ![Shoulders on both sides](docs/images/rack_shoulder.png) | ![Recesses on both sides](docs/images/rack_recess.png) |

### Worm and worm wheel

![Worm and worm wheel](docs/images/worm-wheel.png)

| Throated worm wheel | Cylindrical worm wheel |
|:---:|:---:|
| ![Throated worm wheel](docs/images/worm_throated.png) | ![Cylindrical worm wheel](docs/images/worm_cylindrical.png) |

- The two shafts cross at right angles without intersecting. The ratio is wheel teeth ÷ worm starts.
- **Worm pitch diameter** determines the lead angle: starts × module ÷ pitch diameter = tan(lead angle). "Automatic" is 10 modules, or larger with many starts.
- **Threaded length** on "Automatic" just covers the range the wheel can reach. A warning appears if the length you enter is too short.
- The teeth of a **throated** wheel wrap around the worm in line contact, as on an ordinary hobbed worm wheel. You can specify its outside diameter. A **cylindrical** wheel is simply a helical gear in point contact, suitable for light loads and easier to machine.
- Both worm and wheel can have shoulders, stepped shafts, a bore and set screw holes.

### Bevel gears

![Bevel gear pair](docs/images/bevel-gear.png)

| Straight | Spiral |
|:---:|:---:|
| ![Straight bevel gear](docs/images/bevel.png) | ![Spiral bevel gear](docs/images/bevel_spiral.png) |

- **Shaft angle Σ** is the angle between the two shafts, commonly 90°.
- **Straight** teeth point toward the cone apex. **Spiral** teeth have an adjustable spiral angle, commonly 35°, and the large gear automatically gets the opposite hand.
- **Face width** is measured along the pitch cone and normally does not exceed 1/3 of the outer cone distance Re. The recommended value is listed below the tooth counts.
- **Profile shift x1** is that of the pinion. The large gear automatically uses the opposite value, so the pitch cones do not change.
- **Back thickness T** is the distance from the root at the large end to the back. The left side is the back at the large end and the right side is the front at the small end. Shoulders and shafts can be added on both sides.
- The results list the **mounting distance**, from the back to the cone apex, which is used to position the gears during assembly.

### Roller cam: roller disc and helical-groove cam

![Roller cam set](docs/images/roller-cam-page.png)

A ring of rollers (cam followers) stands on a disc that lies flat, and a cylindrical cam above pushes them with its helical groove. The two shafts cross at right angles without intersecting, and the disc turns in fixed proportion to the cam. This is a constant-velocity drive, not intermittent indexing.

- **Ratio** is number of rollers ÷ cam starts. With 24 rollers and a single-start cam, the disc turns 15° per cam revolution.
- **Backlash j** is how much wider the groove is than the roller diameter. A value of 0 is zero backlash: the rollers just touch both sides of the groove.
- Both sides of the helical groove are calculated from the actual path of the rollers as the disc turns, so the whole groove fits the rollers closely. Toward the ends of the cam, the path moves farther from the cam axis, the rib becomes thinner and the pressure angle larger. The results list the values at both ends.
- **Center distance a** is the distance between the shafts seen from above. **Cam axis height H** is determined by roller width, clearance and engagement depth.
- On "Automatic", **cam outside diameter and length** give about 4 rollers in the groove on average, with a diameter that also accommodates the cam's bore, shoulders and shafts.
- **Rollers** can be generated together with their studs. To use purchased cam followers, enter the diameter, width and stud diameter from the catalog and turn off "Generate rollers" (產生滾子). Only the holes for the studs then remain on the disc.
- The roller disc can have a ring of **bolt holes**, and both cam and disc can have a bore, shoulders, stepped shafts and set screw holes. The left side of the disc is the bottom, and the right side is the top, where the rollers are mounted.

### Strain wave gear

![Strain wave gear set](docs/images/strain-wave-page.png)

An elliptical wave generator stretches the thin-walled flexspline so that it meshes with the circular spline only at the two ends of the major axis. The circular spline always has 2 more teeth than the flexspline, so with each revolution of the wave generator the flexspline moves back by only 2 teeth. A single stage therefore achieves a large reduction.

- **Ratio**: with the circular spline fixed and output from the flexspline, it is flexspline teeth ÷ 2, in the opposite direction to the input. With the flexspline fixed and output from the circular spline, it is circular spline teeth ÷ 2, in the same direction. For a flexspline with 100 teeth, these are 50 and 51.
- **Tooth profile**: with "S-shaped" (S 形), about 30% of the teeth are in contact at once. "Involute" (漸開線) teeth can be cut with an ordinary hob, but only about 10% are in contact at once.
- The **flexspline** comes in three shapes. The **cup** has a thin bottom with a boss in the middle for bolting on the output part. The wall of the **hat** turns outward into a flange, leaving the center open for a hollow shaft. The **tube** is open at both ends. Inside diameter, wall thickness, length, bottom thickness, fillets, boss or flange, and bolt holes can all be entered, and the cup can also have a bore and an integral stepped output shaft.
- The major and minor diameters of the **wave generator** are calculated from the deflection. Its thickness, bore, shoulders, stepped shafts and set screw holes are adjustable.
- For the **flexible bearing**, "Generate bearing" (產生軸承) outputs the inner ring, outer ring and balls (without a cage). To use a purchased bearing, choose "Leave space only" (只留空間). With "No bearing" (不用軸承), the wave generator slides directly inside the flexspline.
- The results list the number of teeth in contact, the clearance between tooth tips at the minor axis and the bending strain below the flexspline tooth roots. A warning appears when strain exceeds the recommended 0.25% for steel. Plastics tolerate more.
- In the assembly file, the flexspline and bearing rings have the elliptical shape they take with the wave generator installed. **When parts are saved to separate files, they are round, as needed for manufacturing**, so use the separate files for machining or printing. If you need only the flexspline, check "Output flexspline only (round, undeformed)" (只輸出柔輪（正圓，未變形）) to save a single file with the round flexspline. This also works for Lite.

### Strain Wave Lite

![Strain Wave Lite set](docs/images/strain-wave-lite-page.png)

The flexspline and circular spline are the same as above. The wave generator is an arm with an ordinary ball bearing at each end of the major axis, stretching the flexspline from the inside. No special flexible bearing is needed, which makes it suitable for building yourself.

- The **two bearings** lie in the same plane. A standard size that fits is chosen automatically (two 608 bearings in the example), or you can enter the inside diameter, outside diameter and width. The results list the center distance between them.
- The **arm** can be a bar or a disc. The bearings sit on pins integral with the arm, or are bolted on through holes. The spacer ring beside each pin touches only the inner ring, so the outer ring can turn freely. Bore, shoulders, stepped shafts and set screw holes are also adjustable.
- The flexspline is supported at only two places and bends naturally elsewhere, so load capacity and rigidity are lower than with an elliptical wave generator, and flexspline strain is about 1.4 times as high.

### Shoulder on the flexspline's output face

| Cup | Hat |
|:---:|:---:|
| ![Shoulder on a cup flexspline](docs/images/flex_shoulder_cup.png) | ![Shoulder on a hat flexspline](docs/images/flex_shoulder_hat.png) |

For both kinds of strain wave gear, the output face of the flexspline can have a shoulder for the bearing that supports the output: the bearing's inner ring fits over the shoulder. Enable "Shoulder" (肩部) on the "Flexspline" (柔輪) tab:

![Flexspline shoulder settings](docs/images/flex-shoulder-page.png)

- With **Bearing** (裝軸承) on "Automatic", the program picks the largest standard deep-groove ball bearing that fits. The shoulder diameter equals the bearing bore and its length equals the bearing width. This is 6805 in the strain wave example and 6806 in the Lite example. You can also pick another size from the list, or choose "Custom size" (自訂尺寸) and enter diameter D2 and length L2.
- The **spacer ring** (墊高圈) is a raised ring at the base of the shoulder that touches only the bearing's inner ring, leaving a gap between the outer ring and the flexspline face. Diameter Dr and height hr are adjustable, and the ring can be omitted.
- On a cup, the shoulder is in the middle of the boss; the bore passes through it and the output shaft continues from it. On a hat, the shoulder is a ring on the flange and the center stays open. A tube has no end face and therefore no shoulder.
- Bolt holes are placed inside the shoulder where possible, passing through its end face so that the bearing does not cover them. If there is not enough space, they are placed outside the shoulder. When the bearing would cover them, a warning appears and states how large the shoulder must be for them to fit.

## Using the command line

```powershell
gear-gen example planetary > spec.json
```

```powershell
gear-gen info --spec spec.json
```

```powershell
gear-gen render --spec spec.json --out preview.png
```

```powershell
gear-gen generate --spec spec.json --out planetary.step
```

| Command | Function |
|---|---|
| `example <type>` | Prints example parameters for a type: `single`, `pair`, `internal`, `planetary`, `rack_pinion`, `worm`, `bevel`, `roller_cam`, `strain_wave`, `strain_wave_lite` |
| `schema` | Prints the JSON Schema of the parameter format |
| `info` | Checks the parameters and prints the results without creating files |
| `render` | Creates a preview image (PNG). `--view iso\|iso-back\|left\|right\|side` sets the direction; `iso-back` looks from the other end, for example at the flexspline's output; for the roller cam, `left` looks from below and `right` from above |
| `generate` | Creates `.step`, `.stp` or `.stl`. `--separate` saves each part to its own file, `--round-flexspline` outputs only the round flexspline of a strain wave gear, and `--tolerance` sets the STL chord error |
| `gui` | Opens the window; `--spec` can specify a parameter file |
| `mcp` | Starts the MCP server |

`--spec` accepts a file path, a JSON string, or `-` to read from standard input. `example` and `schema` print their content directly. The JSON printed by `info`, `render` and `generate` includes `"ok": true`. On failure it contains `"ok": false`, with `error` explaining what to change, and the exit code is 1 (0 on success). If a command or option is mistyped, usage information is written to standard error and the exit code is 2.

## For AI agents

Click "AI agent…" at the upper right of the window to copy a configuration with the path already filled in. It takes one of the two forms below.

MCP configuration file. In Claude Desktop, open it from Settings → Developer → Edit Config, and restart after adding this:

```json
{
  "mcpServers": {
    "gear-gen": { "command": "C:\\path\\gear-gen-gui.exe", "args": ["mcp"] }
  }
}
```

Or register it in Claude Code:

```powershell
claude mcp add --scope user gear-gen -- "C:\path\gear-gen-gui.exe" mcp
```

| Tool | Function |
|---|---|
| `gear_example` | Gets complete example parameters for a type |
| `gear_calculate` | Checks parameters and returns all dimensions, center distance, contact ratio, interference checks and warnings |
| `gear_render` | Returns a preview image so that the agent can see the result |
| `gear_generate` | Writes a STEP or STL file |
| `gear_load_spec` | Opens a parameter file, for example one the user saved in the window |
| `gear_save_spec` | Saves a parameter file that the user can open in the window |

In file paths, `~` can stand for the user folder, for example `~/Desktop/gear.step`.

When only the center distance is known, the agent can set `sizing.mode` to `center_distance` so that the program determines the tooth counts, then read the tooth counts and profile shifts used from the results. With custom tooth counts (`keep_teeth`), `center_distance_range` in the results is the range of center distances available for those counts.

Agents without MCP can use the command line with the same workflow: `example` → edit the JSON → `info` → `render` → `generate`. Misspelled field names are reported as errors and are not ignored.

## Parameter format

Lengths are in mm and angles in degrees. Omitted fields use their defaults.

```json
{
  "common": { "module": 2, "face_width": 20, "helix_angle": 30, "herringbone": true },
  "assembly": {
    "type": "pair",
    "pinion": {
      "teeth": 18,
      "bore": { "enabled": true, "shape": "hex", "size": 8 },
      "hub_left": { "enabled": true, "diameter": 24, "length": 10 },
      "set_screw": { "enabled": true, "diameter": 3.3, "side": "left" }
    },
    "gear": { "teeth": 36, "bore": { "enabled": true, "shape": "square", "size": 10 } }
  }
}
```

To have the tooth counts determined from the center distance, write `assembly` like this:

```json
{
  "assembly": {
    "type": "pair",
    "sizing": { "mode": "center_distance", "center_distance": 50, "ratio": 2.5 }
  }
}
```

A rack with a shoulder on the left, a recess on the right, and a chamfer along the whole tooth profile on the left face:

```json
{
  "assembly": {
    "type": "rack_pinion",
    "pinion": { "teeth": 20, "bore": { "enabled": true, "size": 8 } },
    "rack": {
      "length": 120,
      "height": 16,
      "left": { "shape": "shoulder", "height": 4, "depth": 5 },
      "right": { "shape": "recess", "height": 3, "depth": 2 },
      "chamfer": { "left": true, "size": 0.4, "edges": "profile" }
    }
  }
}
```

A sun gear with shafts on both sides, plus a planet carrier:

```json
{
  "assembly": {
    "type": "planetary",
    "sun": {
      "teeth": 15,
      "shaft_left": [{ "diameter": 18, "length": 4 }, { "diameter": 10, "length": 20 }],
      "bore": { "enabled": true, "shape": "hex", "size": 5, "depth": 15, "side": "left" }
    },
    "planet": { "teeth": 15, "bore": { "enabled": true, "size": 5 } },
    "planet_count": 3,
    "carrier": {
      "enabled": true,
      "side": "right",
      "thickness": 6,
      "seat": "pin",
      "shaft": [{ "diameter": 20, "length": 5 }, { "diameter": 12, "length": 18 }]
    }
  }
}
```

Worm and worm wheel:

```json
{
  "common": { "module": 2, "face_width": 16 },
  "assembly": {
    "type": "worm",
    "worm": {
      "starts": 2,
      "pitch_diameter": 24,
      "shaft_left": [{ "diameter": 14, "length": 5 }, { "diameter": 10, "length": 15 }],
      "shaft_right": [{ "diameter": 14, "length": 5 }]
    },
    "wheel": { "teeth": 40, "form": "throated", "bore": { "enabled": true, "size": 12 } }
  }
}
```

Spiral bevel gears:

```json
{
  "common": { "module": 2, "face_width": 12, "helix_angle": 35 },
  "assembly": {
    "type": "bevel",
    "shaft_angle": 90,
    "pinion": { "teeth": 20, "bore": { "enabled": true, "size": 8 } },
    "gear": { "teeth": 40, "hub_left": { "enabled": true, "diameter": 30, "length": 10 } }
  }
}
```

Roller cam with zero backlash and 12 bolt holes in the roller disc:

```json
{
  "common": { "helix_hand": "right", "backlash": 0 },
  "assembly": {
    "type": "roller_cam",
    "cam": {
      "starts": 1,
      "shaft_left": [{ "diameter": 30, "length": 6 }, { "diameter": 20, "length": 24 }],
      "shaft_right": [{ "diameter": 30, "length": 6 }, { "diameter": 20, "length": 24 }]
    },
    "disc": {
      "thickness": 12,
      "bore": { "enabled": true, "size": 20 },
      "bolts": { "enabled": true, "count": 12, "diameter": 6.6 }
    },
    "rollers": { "count": 24, "circle_diameter": 140, "diameter": 12, "width": 8 }
  }
}
```

Strain wave gear with a 6805 bearing (25 × 37 × 7 mm) on the shoulder of the flexspline's output face:

```json
{
  "common": { "module": 0.5, "face_width": 8, "backlash": 0.02 },
  "assembly": {
    "type": "strain_wave",
    "flexspline": {
      "teeth": 100,
      "bottom": "cup",
      "bolts": { "enabled": true, "count": 6, "diameter": 3.4 },
      "shoulder": { "enabled": true, "diameter": 25, "length": 7 },
      "bore": { "enabled": true, "size": 12 }
    },
    "circular_spline": { "bolts": { "enabled": true, "count": 8, "diameter": 3.4 } },
    "generator": {
      "bore": { "enabled": true, "size": 8 },
      "hub_left": { "enabled": true, "diameter": 18, "length": 7 },
      "set_screw": { "enabled": true, "diameter": 3, "side": "left" }
    }
  }
}
```

Strain Wave Lite with a hat flexspline and a disc arm that holds two 608 bearings in holes:

```json
{
  "common": { "module": 1, "face_width": 10, "backlash": 0.04 },
  "assembly": {
    "type": "strain_wave_lite",
    "flexspline": { "teeth": 60, "bottom": "hat", "shoulder": { "enabled": true } },
    "arm": { "shape": "disc", "seat": "hole", "bore": { "enabled": true, "size": 5 } },
    "bearings": { "inner_diameter": 8, "outer_diameter": 22, "width": 7 }
  }
}
```

**`common`: shared by the whole set**

The roller cam uses only `helix_hand` and `backlash`. Strain wave gears use only `module`, `face_width` and `backlash`, plus `pressure_angle` for involute teeth.

| Field | Default | Description |
|---|---|---|
| `module` | 2 | Normal module; axial module of the worm for a worm and wheel, module at the large end for bevel gears |
| `pressure_angle` | 20 | Normal pressure angle |
| `face_width` | 10 | Shared thickness (face width); wheel thickness for a worm and wheel, tooth length along the pitch cone for bevel gears |
| `helix_angle` | 0 | Helix angle at the pitch circle, 0 for spur gears; spiral angle for bevel gears, 0 for straight teeth; not used for a worm and wheel |
| `helix_hand` | `right` | Hand of the first gear (or worm, or cam); the others are determined automatically; for herringbone gears, it refers to the left half |
| `herringbone` | `false` | Herringbone gears; `helix_angle` must be greater than 0; not used for a worm and wheel or bevel gears |
| `backlash` | 0 | Backlash at the pitch circle for each mesh; for the roller cam, how much wider the groove is than the roller diameter |
| `addendum_coef`, `dedendum_coef`, `root_fillet_coef` | 1, 1.25, 0.38 | Addendum, dedendum and root fillet coefficients (multiples of the module) |

**`assembly`: depends on `type`**

| `type` | Contents |
|---|---|
| `single` | `gear` |
| `pair` | `sizing`, `pinion`, `gear` |
| `internal` | `sizing`, `pinion`, `ring` |
| `planetary` | `sizing`, `sun`, `planet`, `planet_count`, `ring`, `carrier` |
| `rack_pinion` | `sizing`, `pinion`, `rack` |
| `worm` | `sizing`, `worm`, `wheel` |
| `bevel` | `shaft_angle` (shaft angle, default 90), `profile_shift` (of the pinion; opposite for the large gear), `pinion`, `gear` |
| `roller_cam` | `center_distance` (distance between the shafts seen from above, 0 is automatic), `cam`, `disc`, `rollers` |
| `strain_wave` | `profile`, `flexspline`, `circular_spline`, `generator`, `bearing` |
| `strain_wave_lite` | `profile`, `flexspline`, `circular_spline`, `arm`, `bearings` |

**Design method (`sizing`)**

| Field | Description |
|---|---|
| `mode` | `teeth` (default) is tooth count mode and `center_distance` is center distance mode; the three fields below are used only in center distance mode |
| `center_distance` | Center distance; from sun to planet for a planetary set, from the pinion axis to the rack's pitch line for a rack and pinion, between the two crossed shafts for a worm and wheel |
| `ratio` | Ratio. For `pair`, large gear teeth ÷ pinion teeth; for `internal`, internal gear teeth ÷ pinion teeth; for `planetary`, 1 + internal gear teeth ÷ sun teeth (sun input, carrier output, internal gear fixed); for `worm`, wheel teeth ÷ worm starts; not used for `rack_pinion` |
| `keep_teeth` | When `true`, uses the tooth counts written in the parts, adjusts only the profile shift and ignores `ratio` |

Center distance mode does not use the `profile_shift` in the parts, and `teeth` is used only when `keep_teeth` is `true`. The `starts` of `worm` is used in both modes. When `pitch_diameter` is 0, the program determines it to match the center distance.

**External gear parts (`gear`, `pinion`, `sun`, `planet`)**

| Field | Description |
|---|---|
| `teeth`, `profile_shift` | Tooth count (5 or more), profile shift coefficient |
| `face_width` | This gear's own thickness, aligned with the middle of the shared thickness; 0 (default) uses the shared thickness |
| `bore` | `enabled`, `shape` (`round`/`square`/`hex`), `size` (diameter; width across flats for square and hexagonal), `depth` (blind hole depth, 0 is through), `side` (whether a blind hole starts at the `left` or `right` end) |
| `hub_left`, `hub_right` | Shoulders: `enabled`, `diameter`, `length` |
| `shaft_left`, `shaft_right` | Stepped shafts, listed outward from the gear, with a `diameter` and `length` for each step; an empty list means no shaft |
| `set_screw` | `enabled`, `diameter`, `side` (`left`/`right`/`both`), `count` (1 or 2), `spacing` (angle between the two holes) |
| `spokes` | Spokes: `enabled`, `count` (default 5), `width`, `thickness` (along the axis, 0 is as thick as the gear), `position` (when thinner than the gear: `left` flush with the left face, `center` centered (default), `right` flush with the right face, `offset` to use an offset distance), `offset` (distance from the middle of the face width, positive toward the right face +Z, used only when `position` is `offset`), `hub_diameter`, `rim_thickness` (from root circle to spokes), `fillet` (at both ends); the program determines the other dimensions when they are 0 (default) |
| `chamfer` | `left`, `right` (whether to chamfer the left and right faces), `size` (size C, 45°), `edges` (`tip` for tips only, `profile` for the whole tooth profile) |

**Internal gear (`ring`)**: `teeth`, `profile_shift`, `face_width`, `chamfer`, `outer_diameter` (0 is automatic). For a planetary set, the program calculates the internal gear's tooth count and profile shift: teeth = sun + 2 × planet.

**Planet carrier (`carrier`)**

| Field | Description |
|---|---|
| `enabled` | Whether to generate the carrier, default `false` |
| `side` | The plate is on the `left` or `right` (default) side of the planets, with the shaft facing outward |
| `diameter`, `thickness` | Plate diameter (0 is automatic), plate thickness |
| `gap` | Axial distance from the planets (including shoulders) to the plate |
| `seat` | `pin` is a pin integral with the plate, `hole` is a through hole |
| `seat_diameter`, `pin_length` | Diameter of the pin or hole, length of the pin; 0 is automatic |
| `bore`, `shaft` | Center bore and stepped output shaft, in the same format as external gears |

**Worm (`worm`)**

| Field | Description |
|---|---|
| `starts` | Number of starts (1 or more) |
| `pitch_diameter` | Pitch diameter; 0 is automatic |
| `length` | Threaded length; 0 is automatic |
| `chamfer`, `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; the chamfer can only be `tip` |

**Worm wheel (`wheel`)**

| Field | Description |
|---|---|
| `teeth`, `profile_shift` | Tooth count (5 or more), profile shift coefficient |
| `form` | `throated` wraps around the worm (default), `cylindrical` is cylindrical |
| `outer_diameter` | Outside diameter of a throated wheel; 0 is automatic |
| `chamfer`, `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; the chamfer of a throated wheel can only be `tip` |

**Bevel gears (`pinion` and `gear` of `bevel`)**

| Field | Description |
|---|---|
| `teeth` | Tooth count (5 or more) |
| `back_thickness` | Thickness from the root at the large end to the back; 0 is automatic |
| `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; the left side is the back at the large end, the right side the front at the small end |

**Helical-groove cam (`cam`)**

| Field | Description |
|---|---|
| `starts` | Number of starts (1 or more), that is, parallel grooves; the disc advances by this many rollers per cam revolution |
| `outer_diameter`, `length` | Outside diameter of the rib, length of the part with the helical groove; 0 is automatic |
| `engagement` | Depth of the roller in the groove, at most the roller width; 0 is automatic (0.8 times the width) |
| `clearance` | Gap between the roller's end face and the groove bottom; 0 is automatic |
| `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; when assembled, the left side faces +Y and the right side −Y |

**Roller disc (`disc`)**

| Field | Description |
|---|---|
| `outer_diameter`, `thickness` | Diameter (0 is automatic), thickness |
| `bolts` | A ring of bolt holes: `enabled`, `count`, `diameter` (of the holes), `circle_diameter` (pitch circle of the holes, 0 is automatic) |
| `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; the left side is the bottom, the right side the top, where the rollers are mounted |

**Rollers (`rollers`)**

| Field | Description |
|---|---|
| `enabled` | Whether to generate the rollers, default `true`; with `false`, the disc only has the holes for the studs |
| `count`, `circle_diameter` | Number of rollers (4 or more), pitch circle diameter of the rollers |
| `diameter`, `width` | Outside diameter and width of the rollers |
| `gap` | Gap between the rollers and the disc; 0 is automatic |
| `stud_diameter` | Stud diameter, also the diameter of the holes in the disc; 0 is automatic (one third of the roller diameter) |
| `chamfer` | 45° chamfer at both ends of the rollers; 0 is no chamfer |

**Tooth profile of strain wave gears (`profile`)**

All lengths are multiples of the module.

| Field | Default | Description |
|---|---|---|
| `form` | `s` | `s` is S-shaped, `involute` is involute |
| `addendum` | 0.7 | Height from the pitch circle to the tooth tips, the same for both gears |
| `clearance` | 0.2 | Gap between the tips and the mating roots |
| `deflection` | 1 | Distance by which the wave generator pushes the flexspline outward at the major axis; 1 is the difference between the two pitch radii, which suits this tooth profile best |
| `root_fillet` | 0.3 | Root fillet radius of the flexspline |

**Flexspline (`flexspline`)**

All diameters are for the round shape before the wave generator is installed. Except for the tooth count, a dimension of 0 (default) is automatic.

| Field | Description |
|---|---|
| `teeth` | Tooth count (10 or more, may be odd); the circular spline has 2 more |
| `inner_diameter`, `wall_thickness` | Inside diameter, wall thickness behind the teeth |
| `length` | Length from the open end to the outside of the bottom |
| `bottom` | `cup` (default), `hat`, or `none` for a tube |
| `bottom_thickness`, `fillet` | Thickness of the thin part of the bottom, inner fillet between wall and bottom |
| `flange_diameter`, `flange_thickness` | Outside diameter and thickness of the thick part of the bottom: the central boss of a cup or the flange of a hat |
| `flange_width` | Flange width of a hat |
| `bolts` | Bolt holes in the thick part of the bottom, in the same format as the roller disc |
| `shoulder` | Bearing shoulder: `enabled`, `diameter` (equal to the bearing bore), `length` (without the spacer ring), and the spacer ring `spacer`: `enabled`, `diameter`, `height` |
| `bore`, `shaft` | Cup only: bore and stepped shaft on the output side, in the same format as external gears |

**Circular spline (`circular_spline`)**: `width`, `outer_diameter` (0 is automatic) and `bolts` (same format as the roller disc).

**Wave generator (`generator`)**: `width` (thickness of the elliptical part, 0 is automatic), plus `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right` and `set_screw` as for external gears. The left side is the open end of the flexspline.

**Flexible bearing (`bearing`)**

| Field | Description |
|---|---|
| `mode` | `make` generates the bearing (default), `reserve` only leaves space, `none` uses no bearing |
| `inner_diameter`, `width` | Inside diameter in the round state, width; 0 is automatic. The outside diameter is the inside diameter of the flexspline |
| `ball_diameter`, `ball_count` | Diameter and number of balls; 0 is automatic |

**Arm (`arm`)**

| Field | Description |
|---|---|
| `shape` | `bar` (default) or `disc` |
| `length`, `width`, `thickness` | Total length of the bar or diameter of the disc, width of the bar, thickness; 0 is automatic |
| `seat`, `seat_diameter`, `pin_length` | `pin` is a pin integral with the arm (default), `hole` is a through hole; diameter of the pin or hole and length of the pin, 0 is automatic |
| `spacer` | Spacer ring beside the bearing: `enabled`, `diameter`, `height`; 0 is automatic |
| `bore`, `hub_left`, `hub_right`, `shaft_left`, `shaft_right`, `set_screw` | Same as external gears; the left side is outside the flexspline, the right side between the two bearings |

**The two bearings (`bearings`)**: `enabled` (with `false`, space is left but no bearings are generated), `inner_diameter`, `outer_diameter`, `width`; 0 is automatic and prefers standard bearings.

**Rack (`rack`)**

| Field | Description |
|---|---|
| `teeth` | Tooth count (1 or more); length = teeth × π × module ÷ cos(helix angle) |
| `length` | Length specified directly; 0 (default) derives it from the tooth count, and `teeth` is not used when greater than 0 |
| `height` | Total height from the bottom to the tooth tips; 0 (default) is automatic, leaving 3 modules below the roots |
| `face_width`, `chamfer` | Same as gears |
| `left`, `right` | Left and right sides of the lower half: `shape` (`none`/`shoulder`/`recess`), `height` (from the bottom), `depth` (of the shoulder or recess) |

## Size limits

### Dimensions without an upper limit

Module, tooth counts, starts, number of rollers, thickness, length, diameter, center distance and ratio have only lower limits. Only values above 1 million km (10¹² mm) or 1 billion teeth are blocked, because anything larger exceeds the precision of the computer's decimal numbers. For a gear with module 0.5 and 99,999,999 teeth, for example, all dimensions can still be calculated, including the pitch diameter of 49,999,999.5 mm.

Solids grow in proportion to the tooth count, so whether they can be generated depends only on this computer's memory. If there is not enough, generation does not start. The program lists the dimensions and states how much memory is needed and how much is available:

| Spur gear, module 0.5, 10 mm thick | Memory during generation | STEP file | STL file |
|---|---|---|---|
| 10,000 teeth (5 m diameter) | About 0.9 GB | About 220 MB | About 84 MB |
| 100,000 teeth (50 m diameter) | About 5.6 GB | About 2.3 GB | About 840 MB |
| 99,999,999 teeth (50 km diameter) | About 5.6 TB | About 2.6 TB | About 840 GB |

Two other limits come from file formats and other software, and the results mention them when they apply. STL coordinates have only single precision, so use STEP for very large parts. CAD programs based on the Parasolid kernel (SolidWorks, NX, Solid Edge and others) can only handle models within 500 m of the origin.

### Lower limits and design ranges

No file is output when a value is out of range. The window, command line and AI agents all receive the reason and the allowed range.

| Item | Range |
|---|---|
| Module | 0.05 mm or more |
| Tooth count | 5 or more; an internal gear has at least 3 more than its pinion; racks 1 or more; worm starts 1 or more; flexsplines of strain wave gears 10 or more |
| Thickness (face width) | 0.1 mm or more |
| Center distance | 0.5 mm or more, and achievable with some tooth counts and profile shifts |
| Ratio | 0.001 or more for external gear pairs, 1.05 or more for internal gear pairs, 2.1 or more for planetary sets, 1 or more for worm sets |
| Number of planets | 1–1000; a warning appears if they touch each other |
| Profile shift coefficient | −2 to 3; −2 to 2 for bevel gears |
| Pressure angle | 5°–45°; above about 32° the dedendum coefficient must also be reduced, otherwise the cutter tip has no width. In that case the maximum usable value is listed |
| Helix angle | 0°–60° |
| Bevel gear shaft angle | 10°–170°; at large angles the two tooth counts must be similar, otherwise one gear becomes a flat crown gear or an internal bevel gear |
| Backlash | 0–1 module |
| Addendum, dedendum and root fillet coefficients | 0.5–2, 0.6–2.5, 0–0.6; the dedendum coefficient cannot be smaller than the addendum coefficient; a fillet coefficient of 0 is a sharp corner. A fillet larger than the tip clearance allows is reduced automatically. Cutter tips for throated worm wheels and bevel gears cannot be sharp, so at least 0.02 is used. The program tells you in both cases |
| Roller cam | 4 or more rollers, diameter 0.3 mm or more, width 0.1 mm or more; backlash at most 1/6 of the roller diameter; 1–1000 bolt holes |
| Strain wave gears | Addendum coefficient 0.3–0.95, tip clearance coefficient 0.05–0.5, deflection coefficient 0.7–1.3, root fillet coefficient 0–0.6; 1–1000 bolt holes |
| STL chord error | 0.0005–1 mm; outside this range the nearest value is used |

### Limits that depend on the shape

The following depend on the size of the part itself. "Wall thickness" in the table is 0.1 module (1/60 of the roller diameter for the roller cam), and at least 0.2 mm.

| Item | Limit |
|---|---|
| Narrowest part of a tooth | With deep undercut, at least 0.02 module must remain at the base of the tooth, or it would break off. The same applies to the root of an internal gear's tooth space. The program explains which parameters to adjust |
| Tip clearance between internal gear and pinion | At least 0.1 module from the pinion tips to the internal gear roots, so the dedendum coefficient usually has to exceed the addendum coefficient by 0.1 or more |
| Diameter of shoulders and the first shaft step | At most root diameter − 2 × wall thickness; for bevel gears, the diameter of the face on that side − 2 × wall thickness. Later shaft steps are not limited |
| Shoulders, each shaft step, bore, set screw holes, carrier pins and holes | Diameter, length and hole dimensions are all 0.01 mm or more |
| Bore | Wall thickness must remain in every section it passes through: the circumscribed circle is at most the diameter of the thinnest section − 2 × wall thickness. For square and hexagonal bores it is 1.414 and 1.155 times the width across flats. If a shaft is thin, use a blind bore that does not reach that section |
| Blind hole depth | From 0.01 mm to total part length − wall thickness |
| Set screw hole diameter | At most 0.9 times the bore size for round and square bores and 0.52 times for hexagonal ones, and no more than shoulder thickness − 0.3 mm |
| Chamfer | 0.01 mm or more. On tips only, it cannot go beyond the involute part of the flank; along the whole profile, it is limited by the tip width. At most 80% of the thickness on one face, or 40% per face when both faces are chamfered or the gear is herringbone |
| Spokes | 2–100. The hub diameter is at least the largest of the bore's circumscribed circle, the shoulders and the first shaft step + 2 × wall thickness; the rim is at least one wall thickness; the thickness is at most the face width, and the offset at most (face width − spoke thickness) ÷ 2; a difference of less than 0.01 mm from a face is made flush; width and fillet must leave space between adjacent spokes. The range is listed when exceeded |
| Internal gear outside diameter | At least root diameter + 0.5 module |
| Total rack height | Tooth height + 0.5 module or more |
| Height of rack shoulders and recesses | 0.01 mm or more, up to one wall thickness below the roots |
| Depth of rack recesses | At most thickness − wall thickness for left and right combined; the depth of shoulders is not limited |
| Carrier pins or holes | Diameter at most the distance between two adjacent planets − wall thickness |
| Carrier plate diameter | At least 2 × (center distance + radius of the pin or hole + wall thickness) |
| Carrier output shaft | When planets are mounted in holes, the first step is at most 2 × (center distance − hole radius − wall thickness) so that it does not cover the holes |
| Worm pitch diameter | The minimum depends on the number of starts and is listed when exceeded. It is 6 mm for module 2 and a single start |
| Thickness of a throated worm wheel | At most the width the worm can wrap, and the hob must not cut into finished teeth; listed when exceeded. Cylindrical wheels are not limited |
| Outside diameter of a throated worm wheel | From the throat diameter to 2 × center distance − 0.5 module; reduced automatically, with a note, when the tips would become pointed |
| Bevel gear face width | Wall thickness must remain at the small end, so it is slightly less than the outer cone distance; the maximum is listed when exceeded. A warning appears above 1/3 of the outer cone distance |
| Bevel gear back thickness | From about one wall thickness up to just before the back shrinks to a point; the range is listed when exceeded |
| Roller pitch circle diameter | A rib must remain between adjacent rollers, at least one wall thickness at its thinnest. The minimum is therefore slightly larger than (roller diameter + backlash + wall thickness) ÷ sin(180° ÷ number of rollers) and is listed when exceeded |
| Roller chamfer and stud diameter | Chamfer at most 0.4 times the smaller of diameter and width; stud diameter at most roller diameter − 2 × chamfer |
| Roller engagement depth | From 0.01 mm to the roller width |
| Cam length | At most 0.95 × pitch circle diameter − roller diameter − backlash. The thinning rib usually sets the limit sooner, and the maximum is listed when exceeded. A warning appears if the cam is too short to push any roller |
| Cam outside diameter | If too small, the rollers extend beyond the side of the cam core; if too large, the cam touches the rollers on the other side. The minimum or maximum is listed when exceeded |
| Cam pressure angle | At most 75°, with a warning above 45° |
| Cam shoulders and first shaft step | Diameter at most groove bottom diameter − 2 × wall thickness |
| Roller disc diameter | At least pitch circle diameter + stud diameter + 2 × wall thickness |
| Roller disc shoulders and first shaft step | One wall thickness must remain to the bolt holes and rollers (on the bottom, the roller holes) |
| Addendum coefficient of strain wave gears | The tips of the two gears must pass each other at the minor axis; with a small deflection coefficient the maximum is below 0.95 and is listed when exceeded |
| Flexspline inside diameter and wall | At least 0.06 mm must remain below the roots; the wall is 0.05 mm or more and thinner than the material below the roots |
| Flexspline bottom thickness and bottom fillet | Bottom thickness 0.05 mm or more; both at most 0.2 times the inside diameter |
| Flexspline length | Must accommodate the face width, the bottom and the transition from ellipse back to circle; the minimum is listed when too short |
| Thickness of the flexspline boss or flange | Must not touch the wall when it is stretched into an ellipse; the maximum is listed when exceeded |
| Flexspline shoulder | Diameter 0.01 mm or more. For a cup, at most boss diameter − 2 × wall thickness, less another 0.02 mm with a spacer ring. For a hat, it must stand on the flange; the minimum is listed when too small, and there is no maximum. Length has no upper limit |
| Circular spline outside diameter | At least root diameter + 0.5 module |
| Flexible bearing | At least 0.05 mm at the thinnest point of both inner and outer rings, and room for at least 3 balls; the range is listed when exceeded. The program warns you if the balls are smaller than 0.5 mm |
| The two Lite bearings | The maximum outside diameter is listed when the bearings would touch each other or would touch the flexspline elsewhere than at the ends of the major axis |

A chamfer along the whole profile moves the root on the end face farther inward, so the limits for shoulders, bore and rack become smaller too.

Examples for module 2:

- External gear with 24 teeth: root diameter 43 mm, shoulders up to 42.6 mm, tip chamfer up to 3.22 mm, whole-profile chamfer up to 1.07 mm.
- Single-start worm with a pitch diameter of 20 mm and a throated wheel with 30 teeth: wheel thickness up to 21.35 mm, outside diameter 64–79 mm.
- Bevel gears with 20/40 teeth and a shaft angle of 90°: outer cone distance 44.72 mm, recommended face width within 14.9 mm.

Roller cam example (24 rollers, Ø12 × 8 mm, pitch circle 140 mm): cam length up to 95.7 mm, roller disc diameter at least 144.4 mm, and shoulders and first shaft step up to 35.8 mm for a Ø50 cam.

Strain wave example (module 0.5, flexspline with 100 teeth): wall 0.05–0.64 mm, flexspline length at least 11.265 mm, cup shoulder diameter up to 43.38 mm, circular spline outside diameter at least 52.15 mm. Lite example (module 1, flexspline with 60 teeth): outside diameter of the two bearings up to 29.25 mm, cup shoulder diameter up to 51.48 mm.

## Geometry notes

- The gear axis is the Z axis, and the teeth run from z = 0 to `face_width`. The left shoulder and left shaft point to −Z, the right shoulder and right shaft to +Z, and the first set screw hole to +X.
- The rack is in the −X direction from the pinion, with its length along Y. The worm is in the −X direction from the wheel, with its axis along Y. For bevel gears, the large gear is at the origin with its back at z = 0; the pinion is in the −X direction, and its axis is the X axis when the shaft angle is 90°. The roller disc is at the origin with its bottom at z = 0 and the rollers standing on the +Z face; the cam is above the rollers in the −X direction, with its axis along Y. All parts of a strain wave gear are on the Z axis; the flexspline teeth start at the open end at z = 0, the output end faces +Z, and the major axis of the wave generator lies along X. When saved separately, each part has its own coordinate system with its axis on Z; a rack has its length along X, its tips toward +Y and its pitch line at y = 0.
- The roots of external gears are generated from the envelope of hobbing with a standard rack, so undercut at low tooth counts appears as it really is. The tip circle is reduced automatically when tips would become pointed.
- With a chamfer along the whole profile, the outline on the end face is parallel to the tooth profile and offset inward by C, so the chamfer has the same width at tips, flanks and roots. With a tip-only chamfer, the chamfer is a conical surface, or a plane on a rack.
- For internal gears, the tip circle and root fillet are adjusted automatically to avoid the path of the pinion tips. Interference may still occur when the difference in tooth counts is too small, and a warning then appears.
- The worm flanks are involute helicoids (type ZI). The flanks of a throated wheel are the envelope generated by rolling with a hob of the same shape.
- Both bevel gear flanks are generated by the same crown gear (octoid profile, as in ordinary cutting), and the tooth height tapers toward the cone apex. Spiral teeth keep a constant spiral angle from the large end to the small end.
- The groove surfaces of the roller cam are the envelope swept by the rollers (cylinders) as the cam turns, and the groove bottom is cylindrical. Each roller and its stud form one solid, shared by all rollers.
- The S-shaped flanks of strain wave gears come from the path of relative tooth motion: half of the path is used, scaled down by half. The teeth of the circular spline are found from the envelope swept by the flexspline teeth as they move along the ellipse, and with backlash 0 they are exactly tangent without overlapping.
- When a real cup flexspline is stretched, its wall tilts slightly along its length. The program designs the teeth from the cross section at the middle of the face width, uses the same section across the full width and does not correct for this tilt.
- The bearings of strain wave gears are simplified shapes without cages or chamfers. For purchased bearings, follow the catalog dimensions.
- Tooth surfaces in STEP are B-spline surfaces with a curve-fitting error of about one hundred-thousandth of the module, or about one twenty-thousandth for throated worm wheels. A STEP file of a set is an assembly that stores each kind of part only once and keeps part names and meshing positions.
- The STL chord error defaults to 1% of the module, limited to between 0.0005 and 0.05 mm, or one thousandth of the module when the module is above 50. The roller cam has no module, so 1/6 of the roller diameter is used in its place for these accuracies.
- Backlash defaults to 0, so flanks are exactly tangent. Set some backlash for 3D printing or actual machining. A little backlash is also recommended for Boolean operations or interference checks in CAD, because tangent flanks may otherwise be mistaken for overlaps.
- Screw holes are plain holes. For tapping, use the tap drill diameter, for example 2.5 mm for M3 and 3.3 mm for M4.
- This program handles geometry only and does not calculate strength or life.

## Tests

```powershell
cargo test --release
```

The tests compare tooth profiles with theoretical formulas and with simulated cutter results; run 150 sets of random parameters (checking closed meshes, volume and interference); check the volume removed by spokes and the limits of each dimension; read STEP files back to verify that every edge lies on its adjacent faces (all ten types enlarged 20 times, with deviations below 0.00003 µm); and actually click through the interface without opening a window. Environment variables change the random tests: `GEAR_CASES` is the number of sets, `GEAR_SEED` selects another batch of parameters, and `GEAR_KIND` tests only one type, for example `bevel`.

The command below saves screenshots of the window in various states to `target\gui` for checking the layout:

```powershell
cargo test --release --test gui -- --ignored
```
