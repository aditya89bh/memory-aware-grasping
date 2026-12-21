### franka_hand (60/60 complete pairs)

| Arm | Retained | Wilson 95 % | Physical failures | Invalid | Applied hold (mean) | Unnecessary hold (mean, n) | Not applied adjustments | Recovery required |
|---|---|---|---|---|---|---|---|---|
| conventional | 56/60 | 0.84-0.97 | 4 | 0 | 20 | 0, 56 | 0 | 0 |
| adaptive | 60/60 | 0.94-1.00 | 0 | 0 | 30 | 9.33, 60 | 0 | 0 |
| adaptive_reduced_hold | 56/60 | 0.84-0.97 | 4 | 0 | 20 | 0, 56 | 0 | 4 |
| adaptive_matched_fixed | 59/60 | 0.91-1.00 | 1 | 0 | 30 | 9.49, 59 | 0 | 0 |
| memory_aware | 60/60 | 0.94-1.00 | 0 | 0 | 23.5 | 2.83, 60 | 0 | 0 |

Memory hold decisions: {'abstained': 6, 'recommended (= baseline)': 15, 'recommended (changes baseline)': 39}; abstentions: {'1 complete hold sweep(s) within the gates': 6}.
Initial-effort decisions: {'adaptive_frozen': 53, 'memory': 7}; executed sources: {'initial_effort': {'baseline': 60}, 'hold_effort': {'baseline': 21, 'memory': 39}}; refused by the controller: 0.
Against adaptive (60 pairs): 39 decision changes, outcomes {'retained_both': 39, 'memory_only': 0, 'reference_only': 0, 'neither': 0}; reference retained but not this arm: 0; the reverse: 0.
Against reduced hold (60 pairs): 21 decision changes, outcomes {'retained_both': 17, 'memory_only': 4, 'reference_only': 0, 'neither': 0}; reference retained but not this arm: 0; the reverse: 4.
Against reduced hold vs adaptive (60 pairs): 60 decision changes, outcomes {'retained_both': 56, 'memory_only': 0, 'reference_only': 4, 'neither': 0}; reference retained but not this arm: 4; the reverse: 0.
