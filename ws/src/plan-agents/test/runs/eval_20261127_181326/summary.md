| case | scene | faults | mode | box | gt | gt_no_rules | box_ok | finished | aborted | rule_viol_actual | verify_problems | retries | replans | try_packs | est_s | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 84.7 |  |  | 44.4 |
| 1 | s2_pepero_jelly | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 25.1 |  |  | 0.0 |
| 2 | s3_oreo_jelly2 | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 40.7 |  |  | 0.0 |
| 3 | s4_pepero2_jelly2 | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 46.3 |  |  | 0.0 |
| 4 | s5_too_many | - | baseline | None | None | None | True | False | True | 0 | 0 | 0 | 0 | 3 |  |  |  | 18.4 |
| 5 | s1_four | 1:drop | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 84.7 |  |  | 44.5 |
| 6 | s1_four | 1:rotate | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 84.7 |  |  | 44.4 |
| 7 | s1_four | 2:offset:0:14:always | baseline | 2 | 2 | 2 | True | False | True | 0 | 3 | 2 | 1 | 2 | 84.7 |  |  | 44.5 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 40.7 |  |  | 0.0 |
| 9 | s1_four | 1:offset:0:30:always | baseline | 2 | 2 | 2 | True | False | True | 0 | 3 | 2 | 1 | 2 | 84.7 |  |  | 44.7 |
| 10 | s6_cold_mix | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 105.3 |  |  | 26.6 |
| 11 | s7_valuable | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 85.3 |  |  | 0.9 |
| 12 | s8_two_valuables | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 72.9 |  |  | 13.3 |
| 13 | s9_cold_vs_heavy | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 |  |  | 0.0 |
| 14 | s10_all_rules | - | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 48.5 |  |  | 20.0 |
| 15 | s6_cold_mix | 1:offset:0:15:always | baseline | 2 | 2 | 1 | True | True | False | 0 | 4 | 3 | 0 | 2 | 105.3 |  |  | 27.0 |
| 16 | s10_all_rules | 2:drop | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 3 | 48.5 |  |  | 20.1 |
| 17 | s11_cylinders | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.7 |  |  | 1.6 |
| 18 | s12_hex | - | baseline | None | None | 2 | True | False | True | 0 | 0 | 0 | 0 | 3 |  |  |  | 100.1 |
| 19 | s13_mixed_shapes | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.0 |  |  | 0.2 |
| 20 | s11_cylinders | 1:rotate | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.7 |  |  | 1.6 |
| 21 | s14_blocks_temp | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 48.6 |  |  | 0.1 |
| 22 | s15_blocks_weight | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 49.9 |  |  | 0.1 |
| 23 | s16_blocks_four | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 50.4 |  |  | 0.1 |
| 24 | s17_blocks_eight | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 118.6 |  |  | 28.6 |
| 25 | s18_blocks_hot | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 60.0 |  |  | 1.3 |
| 26 | s19_blocks_conflict | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 89.3 |  |  | 107.1 |
| 27 | s20_fill_exact | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 96.0 |  |  | 2.3 |
| 28 | s21_fill_overflow | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 170.3 |  |  | 31.2 |
| 29 | s22_fill_layers | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 96.2 |  |  | 0.5 |
| 30 | s23_fill_conflict | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 97.1 |  |  | 14.5 |
| 31 | s24_fill_std_blocks | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 66.5 |  |  | 0.2 |
| 32 | s22_fill_layers | 3:offset:0:12:always | baseline | 1 | 1 | 1 | True | True | False | 0 | 1 | 1 | 0 | 1 | 96.2 |  |  | 0.5 |

**baseline**: 상자 정답 33/33, 완료 29/33