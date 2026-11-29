| case | scene | faults | mode | box | gt | gt_no_rules | box_ok | finished | aborted | rule_viol_actual | verify_problems | retries | replans | try_packs | est_s | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 10 | s6_cold_mix | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 104.8 |  |  | 3.0 |
| 10 | s6_cold_mix | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 13 | 104.8 | 27 | 246037 | 39.1 |
| 11 | s7_valuable | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 94.9 |  |  | 0.8 |
| 11 | s7_valuable | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 94.9 | 17 | 76701 | 17.3 |
| 12 | s8_two_valuables | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 92.1 |  |  | 12.1 |
| 12 | s8_two_valuables | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 8 | 92.1 | 22 | 159834 | 28.3 |
| 13 | s9_cold_vs_heavy | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 |  |  | 0.0 |
| 13 | s9_cold_vs_heavy | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 9 | 38.8 | 21 | 114313 | 20.6 |
| 14 | s10_all_rules | - | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 48.5 |  |  | 3.3 |
| 14 | s10_all_rules | - | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 9 | 48.5 | 23 | 164242 | 24.1 |
| 15 | s6_cold_mix | 1:offset:0:15:always | baseline | 2 | 2 | 1 | True | True | False | 0 | 3 | 2 | 1 | 2 | 106.3 |  |  | 3.5 |
| 15 | s6_cold_mix | 1:offset:0:15:always | llm | None | 2 | 1 | False | False | True | 0 | 0 | 0 | 0 | 13 |  | 17 | 112505 | 20.2 |
| 16 | s10_all_rules | 2:drop | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 3 | 48.5 |  |  | 3.3 |
| 16 | s10_all_rules | 2:drop | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 9 | 48.5 | 26 | 190724 | 31.1 |

**baseline**: 상자 정답 7/7, 완료 7/7

**llm**: 상자 정답 6/7, 완료 6/7

### LLM 정리 방법 설명
- case 10 (s6_cold_mix -): 냉장 물건을 아래에 두고, 같은 종류끼리 모아 배치
- case 11 (s7_valuable -): 귀중품을 위로 배치하고, 같은 종류의 물건을 모아 정리했습니다.
- case 12 (s8_two_valuables -): 모든 물건이 들어가고 포장 조건을 지키는 가장 작은 상자에 최적화된 움직임 계획
- case 13 (s9_cold_vs_heavy -): 냉장 물건을 먼저 넣고, 로봇 움직임이 가장 적은 계획을 선택
- case 14 (s10_all_rules -): 큰 물건과 바닥 면적이 넓은 물건을 먼저 배치하고, 귀중품은 마지막에 위로 배치
- case 15 (s6_cold_mix 1:offset:0:15:always): 모든 상자에서 포장 조건을 만족하는 배치를 찾을 수 없습니다.
- case 16 (s10_all_rules 2:drop): 큰 물건과 바닥 면적이 넓은 물건을 먼저 배치하고, 귀중품은 마지막에 위로 배치