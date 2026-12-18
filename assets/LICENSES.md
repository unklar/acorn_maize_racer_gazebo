# Environment asset licenses

## Ground textures

- `ground/dirt` — **brown_mud_02** from [Poly Haven](https://polyhaven.com/a/brown_mud_02), CC0.
  Files: `dirt_albedo.jpg`, `dirt_normal.jpg`, `dirt_roughness.jpg`.
- `ground/grass` — **Grass004** from [ambientCG](https://ambientcg.com/view?id=Grass004), CC0.
  Files: `grass_albedo.jpg`, `grass_normal.jpg`, `grass_roughness.jpg`.

Both are used as tiled PBR albedo/normal/roughness maps. The files use unique
names because Gazebo's Ogre2 texture cache is keyed by filename; two maps both
called `albedo.jpg` would otherwise share whichever texture was loaded first.
No attribution is required by CC0; sources are listed for provenance.

## Sky cubemap

- `sky/yokohama2` and `sky/yokohama2.dds` — **Yokohama2** cubemap by
  **Emil Persson (Humus)**, <http://www.humus.name>, licensed under
  **CC BY 3.0** (<https://creativecommons.org/licenses/by/3.0/>).

The six original faces are kept in `sky/yokohama2/`; `yokohama2.dds` is
generated from them by `scripts/make_cubemap_dds.py`.

## Human actors

- `models/acorn_human_v0` through `models/acorn_human_v3` — animated human
  **actor** model by **Mingfei** on Gazebo Fuel,
  <https://fuel.gazebosim.org/1.0/Mingfei/models/actor>, licensed under
  **CC BY 4.0** (<https://creativecommons.org/licenses/by/4.0/>).

The variants change the sweater, jeans and (for some variants) skin colours.
The original rig and stand/walk animations are preserved.
`models/acorn_worker_v0` through `models/acorn_worker_v3` are derived worker
copies of these actors for the in-field walkers; a yellow safety vest with
reflective bands plus a clipboard are appended as skinned geometry by
`scripts/add_worker_equipment.py` (with the same additions in the generated
kick animation). Each model directory contains an `ATTRIBUTION.txt` with the
same notice, plus a worker-copy note for the worker models.

## Trees

- `models/acorn_tree_01` through `models/acorn_tree_05` — **NormalTree**
  models from the **Ultimate Stylized Nature Pack** by **Quaternius**,
  <https://quaternius.com>, downloaded from
  <https://poly.pizza/m/etFGNvsiFv>, licensed under **CC0 1.0**
  (<https://creativecommons.org/publicdomain/zero/1.0/>).
- `models/acorn_pine_01` through `models/acorn_pine_03` — **PineTree**
  models from the same pack, downloaded from
  <https://poly.pizza/m/w8ZaiYjK8C>, also **CC0 1.0**.

The source glTF scene was split into bark and leaf meshes, the leaf material
was changed to alpha masking, and the textures were reduced to 512 px for the
simulation. Each model directory contains an `ATTRIBUTION.txt` with the same
notice.

## Bushes, grass, and rocks

- `models/acorn_bush_01` through `models/acorn_bush_03` — **Bush**,
  **Bush_Flowers**, and **Plant** models from the **Ultimate Stylized
  Nature Pack** by **Quaternius**, <https://quaternius.com>, downloaded
  from <https://poly.pizza/m/J2h3HrO356>, **CC0 1.0**.
- `models/acorn_grass_01` and `models/acorn_grass_02` — **Grass_Small**
  and **Grass_Large_Extruded** from the same pack, downloaded from
  <https://poly.pizza/m/UGTOzcO3P2>, **CC0 1.0**.
- `models/acorn_rock_01` and `models/acorn_rock_02` — **Rock_1** and
  **Rock_5** from the same pack, downloaded from
  <https://poly.pizza/m/gYhoEOKItJ>, **CC0 1.0**.

The models were split/centered, leaf materials changed to alpha masking,
and textures reduced to 512 px. Attribution is also kept in each model
directory.
