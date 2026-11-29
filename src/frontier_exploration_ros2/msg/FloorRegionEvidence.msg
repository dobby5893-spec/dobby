uint8 VERIFIED_ENCLOSED=1
uint8 TRANSITION=2
uint8 VERIFIED_UNOBSERVABLE=3
uint8 VERIFIED_INACCESSIBLE=4
uint64 region_id
float64 area
uint8 classification
uint64 dependency_id
# Cells remain raw unknown for VERIFIED_UNOBSERVABLE and VERIFIED_INACCESSIBLE.
uint32[] floor_cells
uint64 unknown_voxels
uint64 tested_tiles
uint64 witness_digest
