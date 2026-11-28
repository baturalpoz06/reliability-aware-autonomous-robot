# Host memory conditions at campaign resume (2026-11-27)

The campaign resumed at order 84 (`R1_M1_P_r02`) on 2026-11-27 at 09:52 local, campaign PID 7760, with the same frozen source
(`64daa024…`) and plan (`941a8fce…`). Orders 0–83 ran on 2026-11-26 and were not repeated. Resumed output:
`results/task12d/campaign_resume_20261127.out`. The first segment's log, `campaign.out`, was left unchanged.

## Changed condition
A process from another project (`edge-ai-industrial-inspection`, `supersimple.run`) ran throughout. It used about 2.29–2.36 GB RSS
and about 1.1 CPU cores, and was not touched. Host RAM is 7.4 GiB and swap is 2 GiB.

| Quantity (MiB unless noted) | Orders 0–83 (26 Nov), from each run's `resources` | Resume (27 Nov) |
|---|---|---|
| MemAvailable before a run | 3503–3797 (median 3683), estimated as avail + sim RSS at the first sample | 2289–2344, measured before launch |
| Minimum MemAvailable during a run | 1875–2284 (median 2046) | order 84: 1348 (harness), 1436 (host sampler) |
| Peak RSS of the simulation process tree | 1384–1773 (median 1632) | order 84: 1761 |
| Swap used | not recorded | 409 before launch; 531→623 during order 84 |
| Swap activity during order 84 | not recorded | pswpout +25 229 pages (~99 MiB), pswpin +1 944 pages |
| Memory PSI avg10 during order 84 | not recorded | max some 0.39 %, full 0.24 % |
| OOM kills | 0 (no OOM text in the launch logs) | 0 (vmstat `oom_kill`) |
| Simulation RTF | 0.985–1.000 (median 1.000) | order 84: 1.000 |

The host sampler (`resume_20261127_host_samples.jsonl`, every 2 s) started about 10 s after the run began. It captured no
pre-launch value; the pre-launch row above comes from a separate reading.

## Implications for the analysis
- From order 84 on, runs have about 0.6 GB less in-run MemAvailable (order 84 vs the 26 Nov minimum) and see light swapping. RTF
  was unchanged in order 84; check RTF, wall-clock durations, timing metrics and infrastructure-failure rates by segment (orders
  0–83 vs 84–149) before pooling.
- The segment boundary falls inside block 2. Treat the segment as a possible confound for resource and timing comparisons. It
  is not part of the preregistered design.
- Real memory headroom comes from these measurements only. No minimum-RAM threshold was imposed.
