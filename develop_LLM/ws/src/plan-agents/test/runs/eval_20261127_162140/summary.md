| case | scene | faults | mode | box | gt | box_ok | finished | aborted | verify_problems | retries | replans | try_packs | tool_calls | tokens | sec |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | s1_four | - | baseline | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 |  |  | 0.0 |
| 0 | s1_four | - | llm | 2 | 2 | True | True | False | 0 | 0 | 0 | 2 | 15 | 45910 | 17.9 |
| 7 | s1_four | 2:offset:0:14:always | baseline | 2 | 2 | True | True | False | 3 | 2 | 1 | 2 |  |  | 0.0 |
| 7 | s1_four | 2:offset:0:14:always | llm | 2 | 2 | True | True | False | 2 | 1 | 1 | 2 | 19 | 63717 | 23.8 |
| 9 | s1_four | 1:offset:0:30:always | baseline | 2 | 2 | True | False | True | 3 | 2 | 1 | 2 |  |  | 0.1 |
| 9 | s1_four | 1:offset:0:30:always | llm | 2 | 2 | True | False | True | 2 | 1 | 1 | 2 | 13 | 37301 | 13.8 |

**baseline**: 상자 정답 3/3, 완료 2/3

**llm**: 상자 정답 3/3, 완료 2/3

### LLM 정리 방법 설명
- case 0 (s1_four -): 큰 물건을 아래에 배치하고, 같은 종류의 물건을 모았습니다.
- case 7 (s1_four 2:offset:0:14:always): 큰 물건을 아래에 배치하고, 같은 종류의 물건을 모았습니다.
- case 9 (s1_four 1:offset:0:30:always): 큰 물건부터 넣고 같은 종류끼리 모았습니다.