# Soukaina's contribution — change log

- Preserved the B1–B4 notebook logic and original implementations of product states, transitions, command selection, and dynamic controller.
- Added reusable CSR construction from Group 2's original successor adapter; preserved nondeterministic successor semantics.
- Added robust rank/fixed-point verification and checks that selected commands decrease rank for **every** possible successor.
- Added independent Group 2 vs Aya comparison on a small real paper-grid subgraph (both original solvers, unchanged).
- Added a separate full-paper-grid run mode that uses Group 2's original transition generator and Aya's original scalable synthesis.
- Student's completed full-grid output: 300,001 states, 205,697,663 successor entries, 33 synthesis iterations, 211,248 winning initial cells; three paper initial conditions winning.
- The only proposed teammate source change is in Group 1's overapproximation, **not included here**, and awaits their approval. Group 2 and Aya's source files are neither altered nor copied into this ZIP.
- Full-grid numerical-enclosure certification is outside the checks performed; the original team's documented floating-point limitations remain.
