| case | scene | faults | mode | boxes | gt | gt_no_rules | box_ok | finished | aborted | rule_viol_actual | verify_problems | retries | replans | try_packs | est_s | route_saving_s | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 83.1 | 1.6 |  |  | 77.1 |
| 0 | s1_four | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 83.1 | 1.6 | 17 | 81550 | 101.2 |
| 1 | s2_pepero_jelly | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 25.1 | 0.0 |  |  | 0.0 |
| 1 | s2_pepero_jelly | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 25.1 | 0.0 | 12 | 46030 | 12.0 |
| 2 | s3_oreo_jelly2 | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 40.6 | 0.0 |  |  | 0.0 |
| 2 | s3_oreo_jelly2 | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 40.6 | 0.0 | 15 | 60632 | 17.1 |
| 3 | s4_pepero2_jelly2 | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 46.3 | 0.1 |  |  | 0.1 |
| 3 | s4_pepero2_jelly2 | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 46.3 | 0.1 | 16 | 73312 | 13.6 |
| 4 | s5_too_many | - | baseline | 2-1+2 | None | None | True | True | False | 0 | 0 | 0 | 0 | 5 | 29.2 | 0.0 |  |  | 37.1 |
| 4 | s5_too_many | - | llm | 2-1+2 | None | None | True | True | False | 0 | 0 | 0 | 0 | 6 | 29.2 | 0.0 | 32 | 214846 | 68.3 |
| 5 | s1_four | 1:drop | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 83.1 | 1.6 |  |  | 79.9 |
| 5 | s1_four | 1:drop | llm | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 83.1 | 1.6 | 19 | 93181 | 114.7 |
| 6 | s1_four | 1:rotate | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 83.1 | 1.6 |  |  | 100.1 |
| 6 | s1_four | 1:rotate | llm | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 83.1 | 1.6 | 19 | 93844 | 125.2 |
| 7 | s1_four | 1:offset:0:14:always | baseline | 2 | 2 | 2 | True | False | True | 0 | 3 | 2 | 1 | 2 | 83.1 | 1.6 |  |  | 44.5 |
| 7 | s1_four | 1:offset:0:14:always | llm | 2 | 2 | 2 | True | False | True | 0 | 2 | 1 | 1 | 2 | 83.1 | 1.6 | 15 | 68754 | 63.1 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | baseline | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 40.6 | 0.0 |  |  | 0.0 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | llm | 2 | 2 | 2 | True | True | False | 0 | 1 | 1 | 0 | 2 | 40.6 | 0.0 | 17 | 71435 | 15.4 |
| 9 | s1_four | 1:offset:0:30:always | baseline | 2 | 2 | 2 | True | False | True | 0 | 3 | 2 | 1 | 2 | 83.1 | 1.6 |  |  | 44.8 |
| 9 | s1_four | 1:offset:0:30:always | llm | 2 | 2 | 2 | True | False | True | 0 | 2 | 1 | 1 | 2 | 83.1 | 1.6 | 15 | 68582 | 58.7 |
| 10 | s6_cold_mix | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 105.0 | 0.3 |  |  | 26.7 |
| 10 | s6_cold_mix | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 3 | 105.0 | 0.3 | 18 | 103157 | 43.3 |
| 11 | s7_valuable | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 85.1 | 0.2 |  |  | 0.9 |
| 11 | s7_valuable | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 85.1 | 0.2 | 17 | 79398 | 17.6 |
| 12 | s8_two_valuables | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 72.9 | 0.0 |  |  | 13.5 |
| 12 | s8_two_valuables | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 72.9 | 0.0 | 16 | 75278 | 27.5 |
| 13 | s9_cold_vs_heavy | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 | 0.0 |  |  | 0.0 |
| 13 | s9_cold_vs_heavy | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 38.8 | 0.0 | 15 | 61331 | 12.8 |
| 14 | s10_all_rules | - | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 48.5 | 0.0 |  |  | 20.1 |
| 14 | s10_all_rules | - | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 0 | 0 | 0 | 5 | 48.5 | 0.0 | 20 | 122621 | 38.6 |
| 15 | s6_cold_mix | 1:offset:0:15:always | baseline | 2 | 2 | 1 | True | True | False | 0 | 3 | 2 | 0 | 2 | 105.0 | 0.3 |  |  | 26.7 |
| 15 | s6_cold_mix | 1:offset:0:15:always | llm | 2 | 2 | 1 | True | True | False | 0 | 2 | 1 | 0 | 3 | 105.0 | 0.3 | 21 | 125492 | 47.0 |
| 16 | s10_all_rules | 2:drop | baseline | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 3 | 48.5 | 0.0 |  |  | 20.1 |
| 16 | s10_all_rules | 2:drop | llm | 2-1 | 2-1 | 2 | True | True | False | 0 | 1 | 1 | 0 | 5 | 48.5 | 0.0 | 22 | 138695 | 41.0 |
| 17 | s11_cylinders | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.5 | 0.2 |  |  | 1.6 |
| 17 | s11_cylinders | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.5 | 0.2 | 17 | 82340 | 17.6 |
| 18 | s12_hex | - | baseline | 2-1+2 | None | 2 | True | True | False | 0 | 0 | 0 | 0 | 5 | 12.8 | 0.0 |  |  | 100.3 |
| 18 | s12_hex | - | llm | 2-1+2 | None | 2 | True | True | False | 0 | 0 | 0 | 0 | 5 | 12.8 | 0.0 | 25 | 121653 | 124.1 |
| 19 | s13_mixed_shapes | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.0 | 0.0 |  |  | 0.2 |
| 19 | s13_mixed_shapes | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 55.0 | 0.0 | 17 | 82311 | 17.2 |
| 20 | s11_cylinders | 1:rotate | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.5 | 0.2 |  |  | 1.6 |
| 20 | s11_cylinders | 1:rotate | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 65.5 | 0.2 | 17 | 82327 | 16.8 |
| 21 | s14_blocks_temp | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 48.4 | 0.2 |  |  | 0.1 |
| 21 | s14_blocks_temp | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 48.4 | 0.2 | 16 | 75004 | 18.8 |
| 22 | s15_blocks_weight | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 49.9 | 0.0 |  |  | 0.1 |
| 22 | s15_blocks_weight | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 49.9 | 0.0 | 16 | 77548 | 15.5 |
| 23 | s16_blocks_four | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 50.4 | 0.0 |  |  | 0.1 |
| 23 | s16_blocks_four | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 50.4 | 0.0 | 16 | 77660 | 15.3 |
| 24 | s17_blocks_eight | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 116.6 | 2.0 |  |  | 28.1 |
| 24 | s17_blocks_eight | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 3 | 116.6 | 2.0 | 26 | 228393 | 53.6 |
| 25 | s18_blocks_hot | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 59.4 | 0.7 |  |  | 1.3 |
| 25 | s18_blocks_hot | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 59.4 | 0.7 | 16 | 76308 | 19.7 |
| 26 | s19_blocks_conflict | - | baseline | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 2 | 88.7 | 0.6 |  |  | 107.0 |
| 26 | s19_blocks_conflict | - | llm | 2 | 2 | 1 | True | True | False | 0 | 0 | 0 | 0 | 3 | 88.7 | 0.6 | 22 | 151990 | 134.8 |
| 27 | s20_fill_exact | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 95.8 | 0.8 |  |  | 0.4 |
| 27 | s20_fill_exact | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 95.8 | 0.8 | 24 | 158944 | 26.2 |
| 28 | s21_fill_overflow | - | baseline | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 169.6 | 0.7 |  |  | 31.2 |
| 28 | s21_fill_overflow | - | llm | 2 | 2 | 2 | True | True | False | 0 | 0 | 0 | 0 | 2 | 169.6 | 0.7 | 27 | 215139 | 55.4 |
| 29 | s22_fill_layers | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 95.5 | 0.8 |  |  | 0.5 |
| 29 | s22_fill_layers | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 95.5 | 0.8 | 24 | 163194 | 24.4 |
| 30 | s23_fill_conflict | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 96.2 | 0.9 |  |  | 14.7 |
| 30 | s23_fill_conflict | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 96.2 | 0.9 | 24 | 162989 | 36.7 |
| 31 | s24_fill_std_blocks | - | baseline | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 66.3 | 0.2 |  |  | 0.2 |
| 31 | s24_fill_std_blocks | - | llm | 1 | 1 | 1 | True | True | False | 0 | 0 | 0 | 0 | 1 | 66.3 | 0.2 | 20 | 111114 | 17.3 |
| 32 | s22_fill_layers | 3:offset:0:12:always | baseline | 1 | 1 | 1 | True | True | False | 0 | 1 | 1 | 0 | 1 | 95.5 | 0.8 |  |  | 0.5 |
| 32 | s22_fill_layers | 3:offset:0:12:always | llm | 1 | 1 | 1 | True | True | False | 0 | 1 | 1 | 0 | 1 | 95.5 | 0.8 | 26 | 183439 | 24.0 |
| 33 | s25_overflow_blocks | - | baseline | 2-1+1 | None | None | True | True | False | 0 | 0 | 0 | 0 | 4 | 26.6 | 0.2 |  |  | 37.3 |
| 33 | s25_overflow_blocks | - | llm | 2-1+1 | None | None | True | True | False | 0 | 0 | 0 | 0 | 4 | 26.6 | 0.2 | 57 | 646975 | 96.0 |

**baseline**: 상자 정답 34/34, 완료 32/34

**llm**: 상자 정답 34/34, 완료 32/34

### LLM 정리 방법 설명
- case 0 (s1_four -): 모든 물건을 포장 조건을 지키며 중(2호) 상자에 배치했습니다.
- case 1 (s2_pepero_jelly -): 모든 물건이 다 들어가는 가장 작은 상자에 포장했습니다. 큰 물건을 먼저 넣고, 같은 온도의 물건을 함께 배치했습니다.
- case 2 (s3_oreo_jelly2 -): 큰 물건을 먼저 아래에 놓고, 같은 종류의 물건을 모아 포장했습니다.
- case 3 (s4_pepero2_jelly2 -): 모든 물건이 다 들어가고 포장 조건을 지키며, 로봇 움직임이 가장 적은 계획
- case 4 (s5_too_many -): 모든 물건을 다 넣을 수 없어서 두 상자로 나누어 포장. 첫 번째 상자에는 부피가 가장 큰 묶음으로 포장하고, 두 번째 상자에는 남은 물건을 포장.
- case 5 (s1_four 1:drop): 모든 물건을 포장 조건을 지키며 중(2호) 상자에 배치했습니다. 마이쮸와 빼빼로는 눕혀서 배치했습니다.
- case 6 (s1_four 1:rotate): 모든 물건을 포장 조건을 지키며 중(2호) 상자에 배치했습니다.
- case 7 (s1_four 1:offset:0:14:always): 모든 물건을 포장 조건을 지키며 수용할 수 있는 가장 작은 상자 중 하나를 선택했으나, 배치 과정에서 문제가 발생하여 중단되었습니다.
- case 8 (s3_oreo_jelly2 2:offset:20:0): 큰 물건을 아래에 두고, 같은 온도의 물건을 함께 배치했습니다.
- case 9 (s1_four 1:offset:0:30:always): 중(2호) 상자에 모든 물건을 넣으려 했으나, 배치 문제로 인해 실패.
- case 10 (s6_cold_mix -): 냉장 물건을 아래에 두고, 모든 물건을 눕혀서 포장 조건을 지켰습니다.
- case 11 (s7_valuable -): 모든 물건이 들어가고 포장 조건을 지키며, 로봇 움직임이 가장 적은 계획
- case 12 (s8_two_valuables -): 모든 물건이 다 들어가고 포장 조건을 지키며, 로봇 움직임이 가장 적은 계획
- case 13 (s9_cold_vs_heavy -): 냉장 물건을 아래에 두고, 같은 물건끼리 모아서 포장
- case 14 (s10_all_rules -): 포장 조건을 지키며 모든 물건을 대(2-1호) 상자에 배치
- case 15 (s6_cold_mix 1:offset:0:15:always): 냉장 물건을 아래에 두고, 같은 온도와 속성끼리 모아 포장했습니다.
- case 16 (s10_all_rules 2:drop): 포장 조건을 지키며 모든 물건을 대(2-1호) 상자에 배치
- case 17 (s11_cylinders -): 냉장 음료 캔을 아래에 두고, 같은 온도의 물건끼리 모아 포장했습니다.
- case 18 (s12_hex -): 모든 물건이 들어가지 않아 가장 큰 상자에 최대한 넣고, 남은 물건은 중간 크기 상자에 포장했습니다.
- case 19 (s13_mixed_shapes -): 냉장 물건을 아래에 두고, 무거운 물건을 아래에 배치하며, 귀중품은 마지막에 위에 놓았습니다.
- case 20 (s11_cylinders 1:rotate): 냉장 음료 캔을 아래에 두고, 같은 온도의 물건끼리 모아 포장했습니다.
- case 21 (s14_blocks_temp -): 냉장 물건을 아래에 배치하고 같은 온도끼리 모았습니다.
- case 22 (s15_blocks_weight -): 상온 물건을 무거운 것부터 아래에 배치하여 포장 조건을 지킴
- case 23 (s16_blocks_four -): 냉장 물건을 아래에, 무거운 물건을 아래에 배치하여 포장 조건을 지킴
- case 24 (s17_blocks_eight -): 냉장 물건을 아래에, 무거운 물건을 아래에 배치하여 포장 조건을 지킴
- case 25 (s18_blocks_hot -): 가장 작은 상자에 모든 물건을 넣고, 로봇의 움직임이 가장 적은 계획을 선택했습니다.
- case 26 (s19_blocks_conflict -): 냉장 물건을 아래에, 무거운 물건을 위에 배치하여 포장 조건을 지킴
- case 27 (s20_fill_exact -): 같은 물건끼리 모으고, 상온 물건을 바닥부터 채워 넣음
- case 28 (s21_fill_overflow -): 모든 물건이 중(2호) 상자에 들어가며, 로봇 움직임이 가장 적은 계획을 선택했습니다.
- case 29 (s22_fill_layers -): 냉장 · 무거운 물건을 아래에, 같은 물건끼리 모아 포장 조건을 지키며 배치
- case 30 (s23_fill_conflict -): 냉장 물건을 아래에, 같은 물건끼리 모아 포장 조건을 지키며 가장 작은 상자에 다 들어감
- case 31 (s24_fill_std_blocks -): 같은 물건끼리 모으기
- case 32 (s22_fill_layers 3:offset:0:12:always): 냉장 · 무거운 물건을 아래에, 상온 · 가벼운 물건을 위에 배치하여 규칙을 지킴.
- case 33 (s25_overflow_blocks -): 부피가 가장 큰 묶음으로 포장

_68/72 행 완료_