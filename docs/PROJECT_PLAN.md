# Project Plan

Duration: October 12 – November 22, 2026 (six weeks). The complete six-week project is committed.
There is no Week 2 go/no-go decision and no cancellation gate at any point.

> **Status of this document:** The roadmap below was supplied in the Task 1.6 planning brief and transcribed
> without invention. It describes the **proposed** plan only. Nothing in it has been implemented or
> demonstrated yet; see `README.md` for the actual current status.

## Project Objective

Develop a simulated autonomous differential-drive robot with:

- Autonomous navigation and obstacle avoidance
- LiDAR, IMU and wheel odometry
- Sensor-health monitoring
- Measurement freshness and uncertainty handling
- Controlled sensor fault injection
- Reliability-aware navigation behavior
- Safe-stop and controlled recovery
- Reproducible baseline-versus-proposed-system experiments

## Roles

- Project owner: final authority over commits, pushes, merges and releases

## Workflow

Each task: estimate time (total and per major stage) → implement the smallest verifiable step → test →
report with actual time. Milestones and significant changes additionally get a read-only technical review pass,
then a further review through the project owner, before approval of the next scope.

## Known Baseline Direction (from Week 1 / Task 1 brief, not yet evaluated)

Prefer a maintained differential-drive simulation (Nav2 minimal TurtleBot simulation or supported
TurtleBot3 Jazzy packages) over a custom robot. Required capabilities: 2D LiDAR, wheel odometry, IMU,
valid TF, a reliable differential-drive command interface, Gazebo Harmonic compatibility.
Week 1 early scope: reproducible simulation startup, robot motion, sensor topic inspection, TF2
verification, simulation-time consistency, automated smoke tests.

## Weekly Milestones

### Week 1 — Robotics Foundations and Simulation

October 12–18, 2026

**Topics**
- ROS 2 nodes, topics, services and actions
- TF2 coordinate transformations
- Differential-drive motion
- Gazebo Harmonic simulation
- LiDAR, IMU and odometry topics
- Simulation-time consistency

**Deliverables**
- Reproducible development environment
- Working simulated robot
- Verified sensor topics
- Valid frame relationships
- Basic robot motion
- Initial repository organization
- Automated smoke tests

**Acceptance:** The simulation launches consistently, the robot can be controlled, and its sensor
measurements are observable and valid.

### Week 2 — Autonomous Navigation and Baseline

October 19–25, 2026

**Topics**
- Nav2 architecture
- Localization
- Global and local planning
- Navigation actions
- Costmaps and obstacle avoidance
- Waypoint navigation
- Baseline safety configuration

**Deliverables**
- Autonomous navigation between predefined goals
- Repeatable navigation scenarios
- Obstacle avoidance
- Documented standard navigation baseline
- Mission logging and initial metrics

**Acceptance:** The robot autonomously executes representative navigation missions under controlled
simulation conditions.

No project cancellation gate is introduced at the end of Week 2.

### Week 3 — Sensor Reliability and Fault Injection

October 26 – November 1, 2026

**Topics**
- Measurement noise and uncertainty
- Missing and delayed messages
- Stale measurements
- Sensor-health monitoring
- Fault detection
- Timestamp handling
- Reproducible fault injection

**Initial fault scenarios**
- LiDAR dropout
- Stale odometry
- Corrupted or noisy measurements
- Delayed sensor messages

**Deliverables**
- Configurable fault-injection framework
- Sensor-health monitoring
- Defined fault scenarios
- Structured logs
- Baseline results under faults
- Automated fault-injection tests

**Acceptance:** Sensor failures can be reproduced, detected or characterized, and evaluated
quantitatively.

### Week 4 — Reliability-Aware Decision System

November 2–8, 2026

**Topics**
- Risk-informed decisions
- Sensor-health aggregation
- Safety supervision
- State machines
- Hysteresis and timeouts
- Safe-stop behavior
- Recovery criteria
- Command arbitration

**Supervisor states**
- NORMAL
- CAUTION
- SAFE_STOP
- RECOVERY

**Deliverables**
- Reliability supervisor
- Documented risk indicators and thresholds
- Navigation intervention mechanism
- Safe-stop implementation
- Controlled recovery logic
- State-transition tests
- Command ownership verification

**Acceptance:** The robot modifies its behavior under defined reliability conditions, stops when
required, and resumes only when recovery conditions are satisfied.

### Week 5 — Benchmarking and Robustness Evaluation

November 9–15, 2026

**Topics**
- Experimental methodology
- Baseline versus reliability-aware comparisons
- Fault detection performance
- Navigation robustness
- Safety-performance trade-offs
- Statistical analysis

**Deliverables**
- Repeated experiments
- Recorded random seeds
- Controlled configurations
- Experimental datasets
- Quantitative comparisons
- Performance plots
- Failure-case analysis

**Acceptance:** The project's main claims are supported by reproducible experimental evidence,
including observed limitations and negative results.

### Week 6 — Final Validation and Portfolio Release

November 16–22, 2026

**Topics**
- Regression testing
- Integration validation
- Reproducibility review
- Documentation
- Results interpretation
- Portfolio presentation

**Deliverables**
- Complete GitHub-ready repository
- Professional README
- Architecture diagrams
- Installation and execution instructions
- Automated tests and CI where feasible
- Reproducible benchmark configurations
- Quantitative results
- Documented limitations
- Demo or reproducible simulation demonstration
- Final technical audit

**Acceptance:** An independent reviewer can understand the architecture, reproduce the main
experiments, inspect the results, and distinguish demonstrated functionality from limitations.

## Required Experimental Standards

**Main research question:** Does reliability-aware navigation improve measurable robustness or
fault-response behavior compared with standard navigation, and what performance costs does it
introduce?

**Required metrics**
- Mission success rate
- Collision count or collision rate
- Time to goal
- Fault detection latency
- Safety intervention frequency
- Recovery success and recovery time
- False-positive safety intervention rate, where measurable

**Experimental controls**
- Comparable robot models and environments
- Consistent baseline configuration
- Recorded parameters and random seeds
- Repeated experiments
- Separation of tuning scenarios from final evaluation
- Reporting of positive and negative results
- No unsupported statistical significance claims
- No fabricated measurements
- Recorded software versions; metrics traceable to raw data
- Raw benchmark data must stay reproducible and traceable even when large raw files (e.g. rosbags,
  `results/raw/`) are excluded from Git: every reported metric must map to a run ID, its configuration,
  seed and software versions, and either a tracked manifest (file names, sizes, checksums) or a documented
  command that regenerates the raw data
- Clear separation of proposed, implemented, tested and experimentally demonstrated behavior

Simulated safety behavior is never presented as a real-world safety guarantee.

## Required Definition of Done

A milestone is complete only when:

1. Its expected behavior has been implemented.
2. Relevant tests have been executed.
3. Important edge cases have been considered.
4. Evidence supports the conclusions.
5. Documentation reflects actual functionality.
6. Changes have been reviewed.
7. Major technical decisions are explainable.

Passing tests alone is not sufficient evidence of system correctness. Verification is not skipped
merely because a calendar week has ended.
