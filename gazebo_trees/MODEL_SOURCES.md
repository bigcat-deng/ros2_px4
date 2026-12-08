# Model sources

## oak_tree

| Field | Value |
| --- | --- |
| Name | Oak tree |
| Owner | OpenRobotics |
| Fuel URI | https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak%20tree |
| Classic mirror | http://models.gazebosim.org/oak_tree/ |
| Download used | `https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak%20tree/tip/Oak%20tree.zip` |
| License | As published on Fuel by OpenRobotics (OSRF model collection) |
| Local path | `models/oak_tree/` |

Vendored into this repo so Gazebo can run offline. Model folder renamed from `Oak tree` to `oak_tree` (no spaces) and `model://` URIs updated accordingly. Mesh/textures otherwise unchanged from Fuel tip.

## pink_tree

| Field | Value |
| --- | --- |
| Name | pink_tree (decorative pink flowering tree) |
| Base mesh | Same Collada mesh as OpenRobotics Oak tree (above) |
| Local path | `models/pink_tree/` |

Gazebo Fuel and `models.gazebosim.org` do **not** currently publish a dedicated pink flowering / cherry-blossom tree. For a free, Gazebo-native asset that works with both **gz-sim** and **Gazebo Classic**, this package derives a decorative pink flowering tree from the OpenRobotics oak:

- Trunk/bark texture kept from the oak model
- Canopy (`branch_diffuse.png`) tinted to sakura-style pink blossoms
- Material script renamed to `PinkTree/*`
- Extra pink ambient/diffuse on the canopy visual for gz-sim PBR/material fallback

If a first-party pink flowering Fuel model appears later, replace `models/pink_tree/` and keep the same `model://pink_tree` name so the world file does not need changes.
