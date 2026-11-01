def predecessor(states, controls, successors, target_states):
    """States with a command guaranteeing entry into target_states."""
    target = set(target_states)
    controls = tuple(controls)
    result = set()

    for state in states:
        for control in controls:
            next_states = set(successors(state, control))

            if next_states and next_states <= target:
                result.add(state)
                break

    return result