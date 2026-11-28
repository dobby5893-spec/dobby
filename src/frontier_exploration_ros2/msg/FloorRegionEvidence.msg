uint8 VERIFIED_ENCLOSED=1
uint8 TRANSITION=2
uint8 VERIFIED_UNOBSERVABLE=3
uint64 region_id
float64 area
uint8 classification
uint64 dependency_id
# Required for VERIFIED_UNOBSERVABLE only. These cells are still raw unknown.
uint32[] floor_cells
uint64 unknown_voxels
uint64 tested_tiles
uint64 witness_digest
