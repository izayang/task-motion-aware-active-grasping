# Equal-budget random view protocol

The [view comparison](README.md) allowed up to three fixed waypoints and eight active decisions. This follow-up gives a random policy and G4 the same candidate pool, camera clearance checks, trajectory planning, in-motion exposures, early stopping and task backend.

G4 ranks feasible views for contact evidence and motion cost. Random-NBV shuffles the distinct candidate views using a seeded permutation, plans in that order and executes the first feasible trajectory. Both policies share ceilings of eight decisions, 80 frames and 180 s of search. Planning effort remains part of measured time.

For every layout and seed, run the two policies consecutively. Balance which runs first, serialize runs and record host load. Count all audited attempts. Resample whole layouts with both seeds together. Report task success, extra contact, distance and total time, with shared successes as a separate subset.

An interrupted run retains completed, audited records. Restart unfinished trials from their initial conditions and compare hashes, seeds and IDs before pooling segments. The [registered order](batch3/registration.json), [recovery log](batch3/recovery.json) and [results](batch3/README.md) document the implementation.
