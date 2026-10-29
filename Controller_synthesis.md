# Controller Synthesis Work: Safety and Reachability

## 1. Objective

This work implements the **controller-synthesis part** of the symbolic-control pipeline described in the scientific paper.

Group 1 already implemented the main abstraction components, including:

- the physical robot model,
- state and control discretization,
- reachable-set overapproximation,
- region definitions,
- symbolic successor generation,
- a small toy symbolic transition system for testing.

The work described here adds:

1. a **Safety Controller**,
2. a **Reachability Controller**,
3. package exports for both controllers,
4. unit tests for both algorithms.

The controller algorithms operate on a finite symbolic transition system through a successor function:

```python
successors(xi, sigma)
```

where:

- `xi` is a symbolic state,
- `sigma` is a symbolic control,
- the returned set contains **all possible symbolic successor states**.

Because the symbolic model is nondeterministic, a controller action is considered valid only when **all possible successors** satisfy the required property.

---

## 2. Files Added or Modified

### Added

```text
src/symbolic_control/safety_controller.py
src/symbolic_control/reachability_controller.py

tests/test_safety_controller.py
tests/test_reachability_controller.py
```

### Modified

```text
src/symbolic_control/__init__.py
```

The package now exports:

```python
from .safety_controller import synthesize_safety_controller
from .reachability_controller import synthesize_reachability_controller
```

and both functions were added to `__all__`.

---

# 3. Safety Controller

## 3.1 Purpose

The safety controller determines the symbolic states from which the robot can remain inside a safe region **for all future time**, despite the possible nondeterministic transitions caused by disturbances and abstraction uncertainty.

The implementation follows **Algorithm 1** from the paper.

The fixed-point computation is:

\[
R_0 = Q_s
\]

\[
R_{k+1} = Q_s \cap Pre(R_k)
\]

where:

- `Q_s` is the set of allowed safe symbolic states,
- `Pre(R_k)` contains the states from which at least one control guarantees that every possible successor belongs to `R_k`.

The iterations stop when:

\[
R_{k+1} = R_k
\]

The final set is the maximal safety domain.

---

## 3.2 Function

The implemented function is:

```python
synthesize_safety_controller(
    states,
    controls,
    safe_states,
    successors,
)
```

It returns:

```python
domain, controller
```

where:

- `domain` is the final safety domain,
- `controller[xi]` contains all controls that are safe from symbolic state `xi`.

---

## 3.3 Implementation Logic

The algorithm starts with all states declared safe:

```python
current = set(safe)
```

For each iteration, every safe state is examined.

For every possible control:

```python
next_states = frozenset(successors(xi, sigma))
```

The control is valid only if:

```python
next_states and next_states <= current
```

This condition has two parts.

### Nonempty successor set

```python
next_states
```

prevents an undefined or missing transition from being accepted accidentally.

### All successors must remain safe

```python
next_states <= current
```

means:

\[
g(\xi,\sigma) \subseteq R_k
\]

This is the robust predecessor condition.

A state is kept in the next safety set if at least one control satisfies this condition.

The process continues until the set no longer changes.

---

## 3.4 Building the Safety Controller

After the final safety domain has been computed, the algorithm checks every control again.

For each state in the final domain, it keeps all controls satisfying:

```python
next_states and next_states <= current
```

The resulting mapping has the form:

```python
controller[xi] = frozenset(valid_controls)
```

For example:

```python
controller[3] = frozenset({1})
```

means that control `1` is a certified safe control from symbolic state `3`.

---

# 4. Reachability Controller

## 4.1 Purpose

The reachability controller determines the symbolic states from which the robot can be guaranteed to reach a specified target set in a finite number of steps.

The implementation follows **Algorithm 2** and the progress condition used by **Theorem 4** in the paper.

The computation begins from the target:

\[
R_0 = Q_a
\]

and repeatedly expands backward:

\[
R_{k+1} = Q_a \cup Pre(R_k)
\]

where `Q_a` is the target set.

A state is added when there exists at least one control whose possible successors are all already in the current reachability set.

---

## 4.2 Function

The implemented function is:

```python
synthesize_reachability_controller(
    states,
    controls,
    target_states,
    successors,
)
```

It returns:

```python
domain, controller, rank
```

where:

- `domain` is the complete reachability domain,
- `controller[xi]` contains controls that guarantee progress toward the target,
- `rank[xi]` records the reachability layer of each state.

---

## 4.3 Reachability Ranks

Target states receive:

```python
rank[xi] = 0
```

A state added during the first expansion receives rank `1`.

A state added during the next expansion receives rank `2`, and so on.

For example:

```text
target       -> rank 0
one step     -> rank 1
two steps    -> rank 2
three steps  -> rank 3
```

The rank is important because the controller should not merely remain inside the final reachability domain.

It must guarantee **progress toward the target**.

For a state with rank `k`, the selected control must force every possible successor into an earlier layer.

This prevents infinite cycles inside the winning domain.

---

## 4.4 Implementation Logic

The algorithm starts with:

```python
current = set(target)
rank = {xi: 0 for xi in target}
```

For every state that is not yet in `current`, every control is checked:

```python
next_states = frozenset(successors(xi, sigma))

if next_states and next_states <= current:
    valid_controls.add(sigma)
```

If at least one valid control exists, the state is added in the next layer.

Its rank is recorded:

```python
rank[xi] = k
```

and the controls that forced the state into the previous reachability set are stored:

```python
controller[xi] = valid_controls
```

Target states are not included in the returned controller mapping because the reachability objective has already been satisfied once the target is reached.

---

# 5. Predecessor Operation

Both algorithms depend conceptually on the predecessor operator:

\[
Pre(R)
=
\{
\xi
\mid
\exists \sigma,\;
g(\xi,\sigma) \neq \emptyset
\text{ and }
g(\xi,\sigma) \subseteq R
\}
\]

At the moment, this logic is implemented directly inside both controller files through:

```python
next_states and next_states <= current
```

A colleague is implementing a separate `predecessor.py`.

When that file is integrated, the duplicated predecessor logic can be replaced by calls to the common predecessor function.

Ideally, the predecessor implementation should return both:

```python
predecessor_states
controls_map
```

because the controller algorithms need not only the predecessor states but also the controls that make each state a predecessor.

For example:

```python
pre_states = {1, 2, 3}

controls_map = {
    1: {0},
    2: {0, 1},
    3: {1},
}
```

The safety controller can use the control map after the final fixed point is found.

The reachability controller should use the controls returned during the iteration in which a state is first added because these are the controls that guarantee progress toward an earlier reachability layer.

---

# 6. Toy Model Used for Testing

The repository already contains:

```text
examples/toy_model.json
examples/group2_starter.py
```

The toy model is a small artificial symbolic transition system.

It is used to test the controller algorithms without running the full symbolic robot abstraction.

It contains only a small number of symbolic states and controls, making the expected behavior easy to verify manually.

A particularly important transition is:

```text
state 3 + control 0 -> {4, 6}
state 3 + control 1 -> {4}
```

State `6` is unsafe.

Therefore:

```text
control 0 -> rejected
control 1 -> accepted
```

Control `0` cannot be considered safe or guaranteed for reachability because one possible successor is state `6`.

This verifies that the controllers correctly consider **all possible successors**, rather than accepting a control because only one possible outcome is good.

---

# 7. Safety Controller Tests

The file:

```text
tests/test_safety_controller.py
```

contains two tests.

## 7.1 Toy Safety Domain and Controls

The first test checks the safety controller on the toy model.

Expected safety domain:

```python
{1, 2, 3, 4, 5}
```

Expected controller:

```python
{
    1: {0},
    2: {0, 1},
    3: {1},
    4: {0},
    5: {0, 1},
}
```

This verifies that:

- safe states are correctly preserved,
- unsafe states are removed,
- controls with at least one unsafe successor are rejected,
- all valid safe controls are returned.

---

## 7.2 Empty Successor Set

The second test defines a transition function that always returns:

```python
frozenset()
```

The expected result is:

```python
domain == frozenset()
controller == {}
```

This test ensures that an empty successor set is not incorrectly treated as a safe action.

---

# 8. Reachability Controller Tests

The file:

```text
tests/test_reachability_controller.py
```

contains three tests.

## 8.1 Reachability Domain, Controls, and Ranks

The first test checks the complete result on the toy model.

Expected domain:

```python
{1, 2, 3, 4, 5}
```

Expected ranks:

```python
{
    5: 0,
    4: 1,
    2: 2,
    3: 2,
    1: 3,
}
```

Expected controls:

```python
{
    4: {0},
    2: {0},
    3: {1},
    1: {0},
}
```

State `5` is not included in the controller mapping because it is already the target.

---

## 8.2 Strict Rank Decrease

The second test verifies that every selected controller action guarantees progress.

For every controller state and every accepted control:

```python
rank[next_xi] < rank[xi]
```

must hold for every possible successor.

This verifies that the robot cannot remain indefinitely in a cycle without reaching the target.

---

## 8.3 Empty Successor Set

The third test checks that a state with no valid successor transition is not incorrectly added to the reachability domain.

Expected result:

```python
domain == {2}
controller == {}
rank == {2: 0}
```

Only the target remains reachable.

---

# 9. Current Test Results

The full project test suite was run with:

```bash
PYTHONPATH=src python -m unittest discover -s tests -v
```

Current result:

```text
Ran 43 tests

OK
```

This includes:

- the tests already provided by Group 1,
- the 5 new safety and reachability controller tests.

The controller-specific tests all pass.

---

# 10. What the Passing Tests Prove

The passing controller tests show that:

- the safety fixed-point implementation behaves correctly on the toy model,
- unsafe nondeterministic controls are rejected,
- empty successor sets are handled correctly,
- the reachability fixed-point implementation behaves correctly on the toy model,
- reachability ranks are correctly assigned,
- controller actions strictly decrease the reachability rank.

The complete project test suite also confirms that the new files have not broken Group 1's existing tested functionality.

---

# 11. What the Passing Tests Do NOT Prove

The current tests do **not** prove that the complete physical robot system is already correct.

The 5 controller tests mainly use the artificial toy symbolic model.

They do not yet run safety and reachability synthesis over the complete symbolic robot abstraction generated from Group 1's discretization and reachable-set calculations.

Therefore, the current status is:

> The controller algorithms are unit-tested and compatible with the project structure, but complete integration and robot-level validation are still required.

---

# 12. Remaining Work

## 12.1 Integrate the Predecessor Implementation

When the colleague responsible for the predecessor sends `predecessor.py`:

1. add the file to `src/symbolic_control/`,
2. verify that it uses the robust condition:

```python
next_states and next_states <= target_set
```

3. import it into the safety and reachability controllers,
4. replace duplicated predecessor loops where appropriate,
5. preserve the valid-control information needed by both controllers,
6. rerun all tests.

The existing controller tests should continue to pass after this refactoring.

---

## 12.2 Add Small Integration Tests with Group 1's Real Transition Generation

Before attempting the entire robot abstraction, add integration tests using a manageable subset of real symbolic states and controls.

These tests should verify that:

- Group 1's real successor generation can be passed directly to the controllers,
- generated successors use valid symbolic state IDs,
- the outside state is handled correctly,
- nondeterministic successors caused by disturbances are handled correctly,
- safety and reachability functions can operate on real Group 1 transitions.

This should be done before full-scale synthesis.

---

## 12.3 Define the Real Safety Set

For the real robot problem, the safe symbolic set must be constructed from the regions defined in the paper.

In particular, cells representing or intersecting the obstacle region must be handled conservatively.

The outside symbolic state must also be considered unsafe for obstacle-avoidance synthesis.

The exact rule should remain consistent with Group 1's region and abstraction semantics.

---

## 12.4 Define the Real Target Set

The target set must be created from the desired target region of the robot mission.

A conservative criterion should be used so that a symbolic target state genuinely represents the required continuous target condition.

---

## 12.5 Run Safety Synthesis on the Real Robot Abstraction

Once the real safe set and symbolic transitions are available:

```text
robot abstraction
      ↓
safe symbolic states
      ↓
safety controller
      ↓
maximal safety domain
```

The result should identify:

- states from which safety can be guaranteed,
- safe controls available from those states.

---

## 12.6 Run Reachability Synthesis on the Real Robot Abstraction

After defining the target:

```text
robot abstraction
      ↓
target symbolic states
      ↓
reachability controller
      ↓
reachability domain + ranks + controls
```

If the robot must reach a target while also avoiding obstacles, reachability should be restricted to states and actions compatible with the safety requirement.

---

## 12.7 Integrate Group 3's Mission Specification

Safety and simple reachability alone do not represent the full mission described in the paper if the robot must visit regions in a specified order.

Group 3 is responsible for the automaton / mission specification.

The final controller may therefore need to operate on a product between:

```text
symbolic robot model
        ×
mission automaton
```

The generic safety and reachability algorithms implemented here should remain reusable on that finite product model.

---

## 12.8 Full Validation

The final validation stage should include:

- predecessor + safety + reachability integration,
- real symbolic transitions,
- real obstacle and target sets,
- representative initial conditions,
- disturbances,
- trajectory simulations,
- verification that unsafe regions are never entered,
- verification that target regions are reached when starting in the reachability domain,
- verification of mission ordering when Group 3's automaton is integrated.

---

# 13. Current Project Status

```text
Group 1 abstraction                     DONE
Safety controller                       DONE
Reachability controller                 DONE
Controller package exports              DONE
Safety unit tests                       DONE
Reachability unit tests                 DONE
All current tests passing               DONE (43 tests)

Separate predecessor integration        PENDING
Real-transition integration tests       PENDING
Real safe-set construction              PENDING
Real target-set construction            PENDING
Full robot safety synthesis             PENDING
Full robot reachability synthesis       PENDING
Group 3 automaton integration           PENDING
Final physical/simulation validation    PENDING
```

---

# 14. Summary

The implemented work provides the two basic controller-synthesis algorithms required for Group 2.

The **safety controller** computes a fixed point that identifies states from which at least one control keeps every possible future symbolic successor inside the safe domain.

The **reachability controller** works backward from the target and assigns ranks to states, keeping only actions that force the system into an earlier layer and therefore guarantee finite progress toward the target.

Both algorithms correctly account for nondeterministic symbolic transitions by requiring the complete successor set of an accepted control to satisfy the required condition.

Five new controller tests have been added and pass successfully. The full repository currently passes 43 tests.

The next main steps are to integrate the colleague's predecessor implementation and then validate the controllers using Group 1's actual symbolic robot transitions before moving to full mission integration.