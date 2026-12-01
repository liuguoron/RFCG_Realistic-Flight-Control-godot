# Credits and asset provenance

This repository mixes original code with a few binary assets. The code license (MIT) does **not**
automatically cover the art, so each item is listed here with its source and status. Check this file
before publishing a release or redistributing the assets.

## Code

| Item | Author | License |
| --- | --- | --- |
| All `*.gd` code, scenes, tests and docs in this repository | sahil Gaikwad (GSRC bane) | MIT — see [LICENSE.txt](LICENSE.txt) |

## Third-party code

| Item | Author | License | Notes |
| --- | --- | --- | --- |
| [`addons/debug_draw_3d`](addons/debug_draw_3d) | Dmitriy Salnikov | MIT | Used by `vehicle/mmt_heli_debug_display.gd` and `vehicle/mmt_com_component.gd`; full license text in `addons/debug_draw_3d/LICENSE` |

## 3D assets — verify before publishing

Everything below is loaded by the demo or by the vehicle scene. Nothing else from the original
project (Sketchfab models, the truck-town prop pack, the Ka-58 blend, extracted texture dumps) is
included.

| Path | What it is | Provenance | Status |
| --- | --- | --- | --- |
| `vehicle/visuals/mh6/mh6_body_v2.glb` | MH-6 fuselage mesh (PBR) | project author — **to confirm** | ⚠ confirm |
| `vehicle/visuals/mh6/mh6_main_rotor_v2.glb` | main-rotor mesh | project author — **to confirm** | ⚠ confirm |
| `vehicle/visuals/mh6/mh6_tail_rotor_v2.glb` | tail-rotor mesh | project author — **to confirm** | ⚠ confirm |
| `vehicle/visuals/mh6/mh6_body.glb`, `mh6_main_rotor.glb`, `mh6_trail_rotor.glb` | earlier low-detail variants (kept for the baked resources) | project author — **to confirm** | ⚠ confirm |
| `vehicle/visuals/mh6/*.tres` (ArrayMesh resources) | baked imports of the GLBs above, used by `vehicle/mh6_little_bird.tscn` | derived from the GLBs above | ⚠ follows the GLBs |
| `vehicle/visuals/mh6/*_Image_0.jpg`, `*_Image_1.png` | textures embedded in the MH-6 GLBs, extracted by Godot's importer | derived from the GLBs above | ⚠ follows the GLBs |
| `textures/helipad.png` | helipad decal under the spawn point | **to confirm** (tutorial/pack asset?) | ⚠ confirm |
| `textures/checker_mask_01.png` | checker mask used by `shaders/world_space_shader.gdshader` (materials `m_default*.tres`) | **to confirm** | ⚠ confirm |
| `icon.svg` | Godot's default project icon (Godot logo) | Godot Engine project template, logo CC BY 4.0 | ⚠ replace or attribute |

`environments/*.tres` are procedural `PhysicalSkyMaterial`/`Environment` resources with no external
textures, and `materials/m_default*.tres` are project-authored `ShaderMaterial` resources, so they
carry no separate asset license.

### If an asset is third-party

1. Replace the file in place (same path and name) — the scenes reference the baked `.tres`
   resources, so re-import the GLB and re-bake the `ArrayMesh` if the mesh changes.
2. Or add the source, author and license to the table above and keep the asset.

The demo does not require any specific art: `vehicle/mh6_little_bird.tscn` only needs the visual
nodes' transforms, so a placeholder mesh can be substituted for a code-only release.
