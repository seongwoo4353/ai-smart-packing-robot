| case | scene | faults | mode | boxes | gt | gt_no_rules | box_ok | finished | aborted | rule_viol_actual | verify_problems | retries | replans | try_packs | est_s | route_saving_s | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 83.1 | 1.6 |  |  | 44.5 |
| 4 | s5_too_many | - | baseline | 2-1+2 | None | None | True | True | False | 0 | 0 | 0 | 0 | 5 | 29.2 | 0.0 |  |  | 21.1 |
| 7 | s1_four | 1:offset:0:14:always | baseline | 2 | 2 | 2 | True | False | True | 0 | 3 | 2 | 1 | 2 | 83.1 | 1.6 |  |  | 44.8 |
| 34 | s26_overflow_mixed | - | baseline | 2-1+1 | None | None | True | True | False | 0 | 0 | 0 | 0 | 4 | 75.5 | 0.6 |  |  | 268.2 |
| 35 | s5_too_many | 2:offset:0:-14:always | baseline | 2-1 | None | None | False | False | True | 0 | 3 | 2 | 0 | 3 | 53.7 | 2.4 |  |  | 21.2 |

**baseline**: 상자 정답 4/5, 완료 3/5