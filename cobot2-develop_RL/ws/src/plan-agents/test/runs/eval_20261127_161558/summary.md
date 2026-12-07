| case | scene | faults | mode | box | gt | box_ok | finished | aborted | verify_problems | retries | replans | try_packs | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 |  |  | 0.0 |
| 1 | s2_pepero_jelly | - | baseline | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 |  |  | 0.0 |
| 2 | s3_oreo_jelly2 | - | baseline | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 |  |  | 0.0 |
| 3 | s4_pepero2_jelly2 | - | baseline | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 |  |  | 0.0 |
| 4 | s5_too_many | - | baseline | None | None | True | False | True | 0 | 0 | 0 | 3 |  |  | 0.0 |
| 5 | s1_four | 1:drop | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 6 | s1_four | 1:rotate | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 7 | s1_four | 2:offset:0:14:always | baseline | 2 | 2 | True | True | False | 3 | 2 | 1 | 2 |  |  | 0.0 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 9 | s1_four | 1:offset:0:30:always | baseline | 2 | 2 | True | False | True | 3 | 2 | 1 | 2 |  |  | 0.1 |

**baseline**: 상자 정답 10/10, 완료 8/10