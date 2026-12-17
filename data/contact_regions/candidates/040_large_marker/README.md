# YCB large marker

The [YCB Google 16k model](https://ycb-benchmarks.s3.amazonaws.com/index.html) represents a capped marker as one rigid object. A cap request means lifting the marker by its cap. The geometry has no removable cap or exposed tip.

[Source archive](https://ycb-benchmarks.s3.amazonaws.com/data/google/040_large_marker_google_16k.tgz) · [Provenance](provenance.json) · [Geometry check](geometry_check.json)

Berk Calli, Arjun Singh, Aaron Walsman, Siddhartha Srinivasa, Pieter Abbeel and Aaron M. Dollar. CC BY 4.0. The original archive contains 4,902,250 bytes and has SHA-256 `393d956da5f6cfe50614829faf4755bdb786c7db95abc1488f3b60505b1e2740`.

The principal extents are 120.89 × 19.61 × 19.20 mm at the original scale. The 16,384 triangles form one closed component with 8,192 vertices after merging texture seams in an inspection copy. A face center above local Y = 0.024 m belongs to the cap (5,689 faces). The remaining 10,695 faces belong to the barrel. The [simulation model](../../simulation/040_large_marker/) uses two convex collision hulls and an assumed mass of 25 g.

[Interactive review](review.html) · [Rendered views](preview.png) · [Top view](top_view.png) · [Eight diagnostic trials](../../../../results/development/execution_selection_20261118/marker_active_vision.md)

![Face labels for a marker-cap grasp](annotation_preview.png)
