from ..overapproximation import reachable_set


def robot_successors(xi, sigma, grid, controls, model):
    """Return all possible symbolic successors for one state-command pair."""
    controls.p(sigma)  # Validate the command (make sure that it exists).

    if type(xi) is not int:
        raise ValueError("State ID must be an integer")

    # Once outside, remain in the outside failure state.
    if xi == 0:
        return frozenset({0})

    # abstraction calculates the reachable enclosure.
    enclosure = reachable_set(xi, sigma, grid, controls, model)

    # Collect every cell intersecting any reachable box.
    successors = set()

    for box in enclosure.boxes:
        successors.update(grid.iter_intersecting_cells(box))

    # Preserve the possibility of leaving the workspace.
    if enclosure.outside_possible:
        successors.add(0)

    return frozenset(successors)

def build_transition_table(state_ids, control_ids, grid, controls, model):
    """Store transitions for requested states and commands, plus outside."""
    states = tuple(dict.fromkeys((0, *state_ids)))
    commands = tuple(control_ids)
    transitions = {}

    for xi in states:
        for sigma in commands:
            transitions[(xi, sigma)] = robot_successors(
                xi, sigma, grid, controls, model
            )

    return transitions
