---
id: TASK-3235
title: Enforce updated identification setpoint limits
status: In Progress
assignee:
  - '@codex'
created_date: '2027-01-02T08:46:15Z'
updated_date: '2027-01-02T08:46:22Z'
field_updated_at:
  status: '2027-01-02T08:46:22.000Z'
  assignee: '2027-01-02T08:46:22.000Z'
labels: []
dependencies: []
ordinal: 264000
workflow_history:
  - at: '2027-01-02T08:46:16Z'
    status: To Do
  - at: '2027-01-02T08:46:22Z'
    from: To Do
    status: In Progress
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Follow-up: implementation and reading began before task creation; update the unexposed identification core limits and validate cancellation and boundary behavior. Coordinate transport and activation in subsequent work.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [ ] #1 Firmware enforces 17–21 C and plus or minus 1.5 K against the desired base.
- [ ] #2 Host tests cover limits and cancellation.
<!-- AC:END -->
