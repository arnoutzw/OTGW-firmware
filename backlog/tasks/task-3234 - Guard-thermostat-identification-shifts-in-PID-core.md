---
id: TASK-3234
title: Guard thermostat identification shifts in PID core
status: In Progress
assignee: []
created_date: '2027-01-02T03:09:04Z'
labels: []
dependencies: []
ordinal: 263000
workflow_history:
  - at: '2027-01-02T03:09:05Z'
    status: In Progress
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Bind each test offset to an in-memory lease and to the existing schedule. Enforce 18–20 C at the PID summing junction. Bench tests only.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [ ] #1 Reject bounds violations before applying offsets
- [ ] #2 Cancel on manual change, expiry and fallback
- [ ] #3 Host tests pass
<!-- AC:END -->
