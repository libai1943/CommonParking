# Descriptors of the 12 frozen parking cases

Generated directly from the released MAT geometry with `tests/ExportSceneDescriptors.m`. Obstacle count and endpoint distance independently agree with `cases/CaseCatalog.csv`. These quantities describe the geometry; they are not a complete scalar difficulty ranking.

All cases use a minimum rear-axle turning radius of 3.3243 m. Clearance is a conservative separating-axis lower bound for the full rectangular vehicle at the stated endpoint; it is not the minimum passage width or clearance of a planned trajectory.

| Case | Obstacles | Endpoint distance (m) | Heading change (deg) | Start clearance lower bound (m) | Goal clearance lower bound (m) |
|---|---:|---:|---:|---:|---:|
| 1 | 3 | 3.205 | 9.000 | 1.519 | 0.522 |
| 2 | 3 | 3.205 | 9.000 | 1.273 | 0.487 |
| 3 | 3 | 6.377 | 92.000 | 0.393 | 0.356 |
| 4 | 4 | 6.205 | 66.000 | 0.764 | 0.372 |
| 5 | 4 | 8.143 | 43.000 | 0.463 | 0.277 |
| 6 | 5 | 7.731 | 97.000 | 0.152 | 0.652 |
| 7 | 6 | 6.963 | 108.193 | 0.711 | 0.254 |
| 8 | 6 | 5.663 | 45.000 | 1.172 | 0.421 |
| 9 | 4 | 4.902 | 9.000 | 2.383 | 0.517 |
| 10 | 4 | 7.899 | 80.000 | 0.873 | 0.506 |
| 11 | 5 | 3.529 | 80.000 | 0.457 | 0.729 |
| 12 | 5 | 8.237 | 97.000 | 0.894 | 0.555 |
