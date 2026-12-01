# Credits and asset provenance

| Scope | License |
| --- | --- |
| Source code written for this repository (`*.gd`, scenes, tests, docs) | MIT — [LICENSE.txt](LICENSE.txt) |
| Code inherited from the project this one started from | MIT (Kextex) |
| MH-6 3D model, its textures and the meshes baked from it | CC BY 4.0 (Muhamad Mirza Arrafi) |
| `textures/checker_mask_01.png` | MIT (bane / A840w) |
| `textures/helipad.png` | CC0 (Kextex demo assets) |
| `addons/debug_draw_3d` | MIT (Dmitriy Salnikov) |

`LICENSE.txt` covers the code only. The art is licensed separately, as described below.

## Code

| Item | Author | License |
| --- | --- | --- |
| All `*.gd` code, scenes, tests and docs in this repository | sahil Gaikwad (GSRC bane) | MIT — see [LICENSE.txt](LICENSE.txt) |

## Base project

This repository began life as an extension of **Vehicle Modeling Toolkit Demo | Godot 4 (C#/.NET)**
by **Kextex** — <https://kextex.itch.io/modular-vehicle-simulation-in-godot-4>.

Per the asset page, *"Demo Code: MIT License. You can use, modify, and distribute the code freely."*
and *"Demo Assets: CC0. Completely free to use."* The MIT permission text in
[LICENSE.txt](LICENSE.txt) applies equally to that demo code; its copyright notice is
**Copyright © Kextex**.

From that base this repository keeps the general vehicle-framework approach (assembly of functional
nodes, module contracts, control allocation), while the MH-6 airframe, main/tail rotor force model,
cascaded FCS, MH-6 adapters, force-shadow recorder and the test suites were written for this
project. All ground-vehicle modules, C# components, demo props and demo scenes of the base project
were removed.

## MH-6 3D model — CC BY 4.0

| | |
| --- | --- |
| Title | **MH-6 Little Bird [Low Poly]** |
| Author | **Muhamad Mirza Arrafi** ([@MirzaArrafiERV_45](https://sketchfab.com/MirzaArrafiERV_45)) |
| Source | <https://sketchfab.com/3d-models/mh-6-little-bird-low-poly-d7068144bfeb4d91bde5d30755657d97> |
| License | [CC BY 4.0](http://creativecommons.org/licenses/by/4.0/) |
| Original | 9.8k triangles / 6.1k vertices, published 2026-10-27 |

**Changes made to the original** (CC BY 4.0 requires this to be stated): the downloaded model was
split in Blender into a fuselage, a main rotor and a tail rotor, each exported as glTF 2.0; three
lower-detail variants (fuselage, main rotor, tail rotor) were exported as well; Godot imported the
GLBs and baked them into the `ArrayMesh` `.tres` resources used by the vehicle scene, and extracted
the embedded textures to `*_Image_0.jpg` / `*_Image_1.png`. The files below are therefore
**modified versions** of the original model, not the original download.

| Path | Contents |
| --- | --- |
| `vehicle/visuals/mh6/mh6_body_v2.glb` | fuselage (split from the original) |
| `vehicle/visuals/mh6/mh6_main_rotor_v2.glb` | main rotor (split from the original) |
| `vehicle/visuals/mh6/mh6_tail_rotor_v2.glb` | tail rotor (split from the original) |
| `vehicle/visuals/mh6/mh6_body.glb`, `mh6_main_rotor.glb`, `mh6_trail_rotor.glb` | reduced-detail variants of the same model |
| `vehicle/visuals/mh6/*.tres` | Godot `ArrayMesh` bakes of the GLBs above |
| `vehicle/visuals/mh6/*_Image_0.jpg`, `*_Image_1.png` | textures embedded in the GLBs, extracted by Godot's importer |

If you reuse the model, a compliant attribution line is:

> "MH-6 Little Bird [Low Poly]" by Muhamad Mirza Arrafi (Sketchfab), licensed under CC BY 4.0.
> Modified: split into fuselage and rotor parts, re-exported as glTF, baked into Godot meshes.

## Other third-party assets

| Path | Item | Author | License |
| --- | --- | --- | --- |
| `textures/helipad.png` | helipad ring decal, taken from the Kextex demo project | Kextex | CC0 (demo assets) |
| `textures/checker_mask_01.png` | 1 m calibration checker, renamed copy from the **Blueprint Prototype Texture** pack | **bane** ([A840w](https://github.com/A840w/blueprint-prototype-textures)) | MIT — <https://store.godotengine.org/asset/bane/blueprint-prototype-textures/> |

The Blueprint Prototype Texture pack is MIT-licensed: *"Free for personal and commercial use.
Attribution appreciated but not required."* Its permission notice is the same MIT text as
[LICENSE.txt](LICENSE.txt), with **Copyright © bane**.

## Assets created for this repository

| Path | Contents |
| --- | --- |
| `shaders/world_space_shader.gdshader`, `materials/m_default*.tres` | triplanar debug/test material (samples the blueprint checker above) |
| `environments/*.tres` | procedural `Environment` + `PhysicalSkyMaterial`, no external textures |

## Third-party code

| Item | Author | License | Notes |
| --- | --- | --- | --- |
| [`addons/debug_draw_3d`](addons/debug_draw_3d) | Dmitriy Salnikov | MIT | Used by `vehicle/mmt_heli_debug_display.gd` and `vehicle/mmt_com_component.gd`; full license text in `addons/debug_draw_3d/LICENSE` |

## Icon

`icon.svg` is Godot's default project icon. The Godot logo is © Godot Engine contributors and
licensed [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/); replace the file if you prefer
your own icon.

## Removing or replacing the art

The flight model does not depend on these assets: `vehicle/mh6_little_bird.tscn` only uses the
visual nodes' transforms, so the meshes can be swapped for placeholders for a code-only release.
Replace the GLB, re-import it, and re-bake the `ArrayMesh` `.tres` if the mesh changes; delete
`vehicle/visuals/mh6/` and the `MMT_Visual_Nodes` subtree for a no-art build.
