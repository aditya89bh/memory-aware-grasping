### robotiq_2f85 (60/60 complete pairs)

| Arm | Retained | Wilson 95 % | Physical failures | Invalid | Applied hold (mean) | Unnecessary hold (mean, n) | Not applied adjustments | Recovery required |
|---|---|---|---|---|---|---|---|---|
| conventional | 54/60 | 0.80-0.95 | 6 | 0 | 2.5 | 0, 54 | 0 | 0 |
| adaptive | 53/60 | 0.78-0.94 | 7 | 0 | 3.48 | 1, 53 | 0 | 1 |
| adaptive_reduced_hold | 55/60 | 0.82-0.96 | 5 | 0 | 2.5 | 0, 55 | 0 | 1 |
| adaptive_matched_fixed | 53/60 | 0.78-0.94 | 7 | 0 | 3.5 | 1, 53 | 0 | 0 |
| memory_aware | 53/60 | 0.78-0.94 | 7 | 0 | 2.65 | 0.113, 53 | 1 | 2 |

Memory hold decisions: {'abstained': 10, 'recommended (changes baseline)': 50}; abstentions: {'1 complete hold sweep(s) within the gates': 10}.
Initial-effort decisions: {'adaptive_frozen': 47, 'memory': 13}; executed sources: {'initial_effort': {'baseline': 60}, 'hold_effort': {'baseline': 10, 'memory': 50}}; refused by the controller: 0.
Against adaptive (60 pairs): 52 decision changes, outcomes {'retained_both': 47, 'memory_only': 0, 'reference_only': 0, 'neither': 5}; reference retained but not this arm: 0; the reverse: 0.
Against reduced hold (60 pairs): 9 decision changes, outcomes {'retained_both': 6, 'memory_only': 0, 'reference_only': 0, 'neither': 3}; reference retained but not this arm: 2; the reverse: 0.
Against reduced hold vs adaptive (60 pairs): 59 decision changes, outcomes {'retained_both': 53, 'memory_only': 2, 'reference_only': 0, 'neither': 4}; reference retained but not this arm: 0; the reverse: 2.
