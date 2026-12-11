from transition_examples import load_toy_model, toy_successors
from symbolic_control.synthesis.predecessor import predecessor


fixture = load_toy_model()


def successors(state, control):
    return toy_successors(state, control, fixture)


result = predecessor(
    states=fixture["states"],
    controls=fixture["controls"],
    successors=successors,
    target_states={5},
)

print("Pre({5}) =", sorted(result))
assert result == {4, 5}