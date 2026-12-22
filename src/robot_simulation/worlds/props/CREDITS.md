# Third-party models

Meshes and textures in this folder are copied unchanged from Gazebo Fuel (https://fuel.gazebosim.org).
Models by Open Robotics are listed under `OpenRobotics/models/<name>`; the cardboard box is
`kjsRobotics/models/Cardboard box`. License terms are as Fuel lists them. CC BY 4.0
(http://creativecommons.org/licenses/by/4.0/) requires this credit, and CC0 does not. The
simulation adds its own box collisions and does not change the meshes.

| Model | Authors (from model.config) | License on Fuel |
| --- | --- | --- |
| VendingMachine | Roselle Carmen | Creative Commons Attribution 4.0 International |
| Cardboard box | Nate Koenig, Cole Biesemeyer | Creative Commons Zero v1.0 Universal |
| 55gal_Drum | Cole Biesemeyer | Creative Commons Attribution 4.0 International |
| FireExtinguisher | (none given in model.config) | Creative Commons Zero v1.0 Universal |
| Fridge | Roselle | Creative Commons Attribution 4.0 International |
| InstrumentCart1 | (none given in model.config; Open Robotics) | Creative Commons Attribution 4.0 International |
| MetalCabinet | Wan Yi Seow | Creative Commons Attribution 4.0 International |
| MetalCabinetYellow | Wan Yi Seow | Creative Commons Attribution 4.0 International |
| Picking_Shelves | Cole Biesemeyer | Creative Commons Attribution 4.0 International |
| SquareShelf | Wan Yi Seow | Creative Commons Attribution 4.0 International |
| StorageRack | Wan Yi Seow | Creative Commons Attribution 4.0 International |

## Room 129 set dressing

Two meshes were renamed to fit the props folder and one image was shrunk; the geometry is
unchanged. CC BY 4.0 asks for this credit.

| Folder | Fuel model | Authors (from model.config) | License on Fuel |
| --- | --- | --- | --- |
| first_aid_cot | OpenRobotics/Bed (original geometry by "hectopod", Sketchfab, CC BY 4.0) | Cole Biesemeyer, hectopod | Creative Commons Attribution 4.0 International |
| task_lamp | OpenRobotics/LampAndStand | Roselle Carmen | Creative Commons Attribution 4.0 International |

The cot's albedo texture is resized from 4096 to 2048 pixels, its normal and roughness maps are
not copied, and the mesh's texture path is updated. The wall liner, board floor, mat and framed
pictures (`wall_liner/`, `plank_deck/`, `floor_mat/`, `framed_notice/`) are original images drawn by
`scripts/make_prop_textures.py`. The column, television, chests and lamps are built from boxes and
cylinders in `fitout.py`.
