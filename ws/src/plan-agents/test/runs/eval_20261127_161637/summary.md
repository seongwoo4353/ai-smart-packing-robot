| case | scene | faults | mode | box | gt | box_ok | finished | aborted | verify_problems | retries | replans | try_packs | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 |  |  | 0.0 |
| 0 | s1_four | - | llm | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 | 15 | 45842 | 17.2 |
| 1 | s2_pepero_jelly | - | baseline | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 |  |  | 0.0 |
| 1 | s2_pepero_jelly | - | llm | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 | 10 | 23654 | 10.1 |
| 2 | s3_oreo_jelly2 | - | baseline | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 |  |  | 0.0 |
| 2 | s3_oreo_jelly2 | - | llm | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 | 13 | 33135 | 11.8 |
| 3 | s4_pepero2_jelly2 | - | baseline | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 |  |  | 0.0 |
| 3 | s4_pepero2_jelly2 | - | llm | 1 | 1 | True | True | False | 0 | 0 | 0 | 1 | 14 | 39748 | 13.2 |
| 4 | s5_too_many | - | baseline | None | None | True | False | True | 0 | 0 | 0 | 3 |  |  | 0.0 |
| 4 | s5_too_many | - | llm | None | None | True | False | True | 0 | 0 | 0 | 4 | 8 | 24125 | 8.0 |
| 5 | s1_four | 1:drop | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 5 | s1_four | 1:drop | llm | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 | 17 | 53238 | 17.3 |
| 6 | s1_four | 1:rotate | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 6 | s1_four | 1:rotate | llm | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 | 17 | 53813 | 21.1 |
| 7 | s1_four | 2:offset:0:14:always | baseline | 2 | 2 | True | True | False | 3 | 2 | 1 | 2 |  |  | 0.0 |
| 7 | s1_four | 2:offset:0:14:always | llm | 2 | 2 | True | True | False | 1 | 0 | 1 | 2 | 17 | 55014 | 18.2 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | baseline | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 |  |  | 0.0 |
| 8 | s3_oreo_jelly2 | 2:offset:20:0 | llm | 2 | 2 | True | True | False | 1 | 1 | 0 | 2 | 15 | 41436 | 15.9 |
| 9 | s1_four | 1:offset:0:30:always | baseline | 2 | 2 | True | False | True | 3 | 2 | 1 | 2 |  |  | 0.1 |
| 9 | s1_four | 1:offset:0:30:always | llm | 2 | 2 | True | False | True | 2 | 1 | 1 | 2 | 13 | 36870 | 14.3 |

**baseline**: 상자 정답 10/10, 완료 8/10

**llm**: 상자 정답 10/10, 완료 8/10

### LLM 정리 방법 설명
- case 0 (s1_four -): 큰 물건부터 넣고 같은 종류끼리 모았습니다. 밀어서 세우기 · 눕히기 동작을 사용했습니다.
- case 1 (s2_pepero_jelly -): 큰 물건을 먼저 넣고 같은 종류의 물건끼리 모아서 포장
- case 2 (s3_oreo_jelly2 -): 큰 물건을 먼저 넣고 같은 종류의 물건을 모았습니다.
- case 3 (s4_pepero2_jelly2 -): 모든 물건이 소(1호) 상자에 잘 들어갔고, 같은 종류의 물건을 모아서 배치했습니다.
- case 4 (s5_too_many -): 모든 물건을 다 넣을 수 있는 상자가 없습니다.
- case 5 (s1_four 1:drop): 큰 물건부터 넣고, 같은 종류끼리 모았습니다. 밀어서 세우기 · 눕히기 동작을 사용했습니다.
- case 6 (s1_four 1:rotate): 큰 물건부터 넣고 같은 종류끼리 모았습니다.
- case 7 (s1_four 2:offset:0:14:always): 같은 종류의 물건을 모아 배치하고, 필요 시 밀어서 세우기 · 눕히기를 사용했습니다.
- case 8 (s3_oreo_jelly2 2:offset:20:0): 큰 물건을 먼저 넣고, 같은 종류의 물건을 모아서 포장했습니다.
- case 9 (s1_four 1:offset:0:30:always): 같은 종류의 물건을 모으고, 일부 물건을 눕혀서 배치