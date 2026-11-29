# Final run: analysis

## Comparisons (blocks per game, second minus first)

- **X1** rule-based + probe, friction 0.3-1.0 (E2) vs rule-based, friction 0.3-1.0 (D2), n 100: 4.07 -> 4.18, diff +0.11 (95% CI -0.15 to +0.37); better/worse/same 14/13/73; Wilcoxon p 0.4668, Holm 0.9337: **no difference found**; early failures only in D2: 4, only in E2: 4
- **X2** rule-based + probe on all blocks, friction 0.3-1.0 (H2) vs rule-based, friction 0.3-1.0 (D2), n 100: 4.07 -> 4.14, diff +0.07 (95% CI -0.37 to +0.51); better/worse/same 27/27/46; Wilcoxon p 0.8691, Holm 0.9337: **no difference found**; early failures only in D2: 6, only in H2: 4
- **X3** random + probe, friction 0.3-1.0 (G2) vs random, friction 0.3-1.0 (F2), n 100: 2.27 -> 2.38, diff +0.11 (95% CI -0.02 to +0.24); better/worse/same 11/5/84; Wilcoxon p 0.1062, Holm 0.3187: **no difference found**; early failures only in F2: 5, only in G2: 2

## Per condition

### D2: rule-based, friction 0.3-1.0
- n 100, mean 4.07, median 4.0, SD 2.20; 6+ blocks 31; longest 8 (trial 513); early failures (<= 1 block) 10; middles 15% of turns; wall 7.9 min per game
- blocks per game: 0: 8, 1: 2, 2: 11, 3: 21, 4: 26, 5: 1, 6: 15, 7: 7, 8: 9
- how games end (outcome, method, layer, step): collapse end-pinch L4 pull x32; collapse end-pinch L5 pull x17; collapse end-pinch L3 pull x17; collapse end-pinch L0 place x11; collapse push L3 pedestal x4; collapse end-pinch L4 place x3; collapse end-pinch L2 pull x3; collapse push L3 place x3

### E2: rule-based + probe, friction 0.3-1.0
- n 100, mean 4.18, median 4.0, SD 2.06; 6+ blocks 33; longest 8 (trial 513); early failures (<= 1 block) 10; middles 15% of turns; wall 8.1 min per game
- blocks per game: 0: 4, 1: 6, 2: 8, 3: 21, 4: 26, 5: 2, 6: 19, 7: 7, 8: 7
- how games end (outcome, method, layer, step): collapse end-pinch L4 pull x32; collapse end-pinch L3 pull x18; collapse end-pinch L5 pull x15; collapse end-pinch L0 place x14; collapse push L3 pull x4; collapse end-pinch L4 place x3; collapse end-pinch L2 pull x3; collapse push L3 pedestal x2
- probe: 0.8 probes per game, 8 rejected, ~0 fallbacks, 2 games ended on a turn with a rejection; median N accepted edge nan (n 0) middle 5.01 (n 76), rejected edge nan (n 0) middle 8.17 (n 8)

### H2: rule-based + probe on all blocks, friction 0.3-1.0
- n 100, mean 4.14, median 4.0, SD 1.96; 6+ blocks 26; longest 8 (trial 503); early failures (<= 1 block) 8; middles 18% of turns; wall 12.3 min per game
- blocks per game: 0: 4, 1: 4, 2: 6, 3: 24, 4: 32, 5: 4, 6: 13, 7: 4, 8: 9
- how games end (outcome, method, layer, step): collapse end-pinch L4 pull x38; collapse end-pinch L5 pull x19; collapse end-pinch L3 pull x15; collapse end-pinch L0 place x6; collapse push L3 pedestal x4; collapse end-pinch L2 pull x3; collapse end-pinch L4 place x2; collapse end-pinch L3 place x2
- probe: 6.1 probes per game, 92 rejected, ~5 fallbacks, 3 games ended on a turn with a rejection; median N accepted edge 3.26 (n 423) middle 5.30 (n 96), rejected edge 7.18 (n 83) middle 7.97 (n 9)

### F2: random, friction 0.3-1.0
- n 100, mean 2.27, median 2.0, SD 1.41; 6+ blocks 2; longest 6 (trial 539); early failures (<= 1 block) 34; middles 27% of turns; wall 5.8 min per game
- blocks per game: 0: 8, 1: 26, 2: 24, 3: 24, 4: 11, 5: 5, 6: 2
- how games end (outcome, method, layer, step): collapse end-pinch L4 pull x16; collapse end-pinch L2 pull x10; collapse end-pinch L5 pull x7; collapse end-pinch L3 pull x7; collapse end-pinch L1 pull x6; collapse end-pinch L0 place x5; collapse push L3 pull x5; collapse end-pinch L0 pull x5

### G2: random + probe, friction 0.3-1.0
- n 100, mean 2.38, median 2.0, SD 1.37; 6+ blocks 2; longest 6 (trial 539); early failures (<= 1 block) 31; middles 24% of turns; wall 6.0 min per game
- blocks per game: 0: 5, 1: 26, 2: 24, 3: 25, 4: 13, 5: 5, 6: 2
- how games end (outcome, method, layer, step): collapse end-pinch L4 pull x18; collapse end-pinch L2 pull x13; collapse end-pinch L3 pull x9; collapse end-pinch L5 pull x8; collapse end-pinch L0 pull x7; collapse push L2 regrab x4; collapse push L3 pedestal x4; collapse push L3 pull x4
- probe: 1.0 probes per game, 19 rejected, ~0 fallbacks, 7 games ended on a turn with a rejection; median N accepted edge nan (n 0) middle 5.01 (n 82), rejected edge nan (n 0) middle 8.91 (n 19)
