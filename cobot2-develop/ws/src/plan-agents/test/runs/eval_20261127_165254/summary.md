| case | scene | faults | mode | box | gt | gt_no_rules | box_ok | finished | aborted | rule_viol_actual | verify_problems | retries | replans | try_packs | est_s | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 10 | s6_cold_mix | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 104.8 |  |  | 8.5 |
| 10 | s6_cold_mix | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 3 | 104.8 | 17 | 83279 | 32.8 |
| 11 | s7_valuable | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 94.9 |  |  | 0.8 |
| 11 | s7_valuable | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 94.9 | 16 | 64651 | 15.1 |
| 12 | s8_two_valuables | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 92.1 |  |  | 16.9 |
| 12 | s8_two_valuables | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 4 | 92.1 | 18 | 97938 | 49.2 |
| 13 | s9_cold_vs_heavy | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 |  |  | 0.0 |
| 13 | s9_cold_vs_heavy | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 | 14 | 48796 | 12.9 |
| 14 | s10_all_rules | - | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 48.5 |  |  | 4.2 |
| 14 | s10_all_rules | - | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 5 | 48.5 | 19 | 102036 | 29.7 |
| 15 | s6_cold_mix | 1:offset:0:15:always | baseline | 2 | 2 | 1 | True | True | False | 0 | 3 | 2 | 1 | 2 | 106.3 |  |  | 8.9 |
| 15 | s6_cold_mix | 1:offset:0:15:always | llm | 2 | 2 | 1 | True | True | False | 0 | 2 | 1 | 1 | 3 | 106.3 | 21 | 110993 | 35.7 |
| 16 | s10_all_rules | 2:drop | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 3 | 48.5 |  |  | 4.1 |
| 16 | s10_all_rules | 2:drop | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 5 | 48.5 | 21 | 116921 | 30.9 |
| 17 | s11_cylinders | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 68.6 |  |  | 5.2 |
| 17 | s11_cylinders | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 68.6 | 16 | 65164 | 19.0 |
| 18 | s12_hex | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.7 |  |  | 0.1 |
| 18 | s12_hex | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.7 | 16 | 65669 | 13.7 |
| 19 | s13_mixed_shapes | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.0 |  |  | 0.4 |
| 19 | s13_mixed_shapes | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.0 | 16 | 65159 | 15.0 |
| 20 | s11_cylinders | 1:rotate | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 68.6 |  |  | 5.2 |
| 20 | s11_cylinders | 1:rotate | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 68.6 | 16 | 65075 | 19.4 |

**baseline**: 상자 정답 11/11, 완료 11/11

**llm**: 상자 정답 11/11, 완료 11/11

### LLM 정리 방법 설명
- case 10 (s6_cold_mix -): 냉장 물건을 아래에 배치하고, 같은 온도끼리 모아 포장 조건을 지킴
- case 11 (s7_valuable -): 큰 물건을 먼저 넣고, 같은 온도끼리 배치하며 귀중품은 마지막에 위로 배치
- case 12 (s8_two_valuables -): 모든 물건이 규칙을 지키며 들어가고, 로봇 움직임이 가장 적은 계획
- case 13 (s9_cold_vs_heavy -): 냉장 물건을 아래에 두고, 무거운 물건을 아래에 두는 조건을 지키며 포장
- case 14 (s10_all_rules -): 포장 조건을 지키면서 가장 작은 상자에 다 들어가지 않아, 큰 상자에서 조건을 지키는 최적의 계획을 선택했습니다.
- case 15 (s6_cold_mix 1:offset:0:15:always): 냉장 물건을 아래에 배치하고, 같은 온도끼리 모아 포장 조건을 지킴.
- case 16 (s10_all_rules 2:drop): 포장 조건을 지키면서 로봇 움직임이 가장 적은 계획
- case 17 (s11_cylinders -): 포장 조건을 지키는 탐색으로 찾음. 로봇 움직임이 가장 적은 계획 선택.
- case 18 (s12_hex -): 조건을 지키는 탐색으로 찾은 배치. 로봇 움직임이 가장 적음.
- case 19 (s13_mixed_shapes -): 포장 조건을 지키는 탐색으로 찾음. 로봇 움직임이 가장 적은 계획 선택.
- case 20 (s11_cylinders 1:rotate): 냉장 물건을 아래에 두고, 같은 온도끼리 모아 포장 조건을 지킴