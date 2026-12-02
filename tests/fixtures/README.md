# Dati reali per i test

Il minimo per provare i singoli stadi della pipeline reale senza camera, robot, Ollama o GraspGen.

| File | Origine |
|---|---|
| `clip_frame_300/color_000300.png`, `depth_000300.png`, `camera.yaml` | registrazione RealSense D456 del laboratorio (`data/recordings/clip/clip`, frame 300): profondità allineata al colore, 16 bit, scala 0.001 m/unità |
| `clip_frame_300/sam3_mask_forceps.png` | maschera di SAM 3 sulle pinze dello stesso frame (prompt `forceps`, confidenza 0.949) |
| `joint_path_pick_and_place.npz` | percorso dei giunti del pick-and-place validato in PyBullet (9 fasi `phase_0..phase_8`, 240 Hz, iiwa 7) dalla run `full_system_20261114_111550` |

Le mesh STL dei test sono generate al volo (`trimesh.creation.box`), non servono file.
