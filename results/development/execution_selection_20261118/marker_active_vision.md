# When the marker becomes visible but stays out of reach

Eight trials crossed the body and cap requests with two orientations and an optional external screen. Each run used visible labels and depth history. The marker retained its original scale.

## Observation and pickup

|ID|Orientation/Occlusion|Task|Stable pickups|Total seconds|Fused frames|View decisions|First frame/Peak visible pixels|Candidate checks|
|---:|---|---|---|---:|---:|---:|---|---|
|1|yaw000_self|Marker body only|True|17.70|12|1|224/359|{'ready': 1}|
|2|yaw000_self|Marker cap only|True|16.90|12|1|64/100|{'ready': 1}|
|3|yaw000_external|Marker body only|False|102.83|80|6|0/938|{'no_motion_plan_found': 16}|
|4|yaw000_external|Marker cap only|False|64.34|80|6|0/316|{'no_motion_plan_found': 8}|
|5|yaw090_self|Marker body only|True|20.39|12|1|186/263|{'ready': 1}|
|6|yaw090_self|Marker cap only|True|18.56|12|1|73/199|{'ready': 1}|
|7|yaw090_external|Marker body only|True|30.20|20|1|32/448|{'approach_plan_incomplete': 1, 'ready': 1}|
|8|yaw090_external|Marker cap only|False|44.39|80|4|0/652|{'no_motion_plan_found': 4}|

## Offline geometry checks

|Trial|Logged checks|Pregrasp mesh intersections|Links involved|
|---:|---:|---:|---|
|3 · 0° Marker body|16|16|Palm ×16, Wrist ×15, Finger ×15|
|4 · 0° Marker cap|8|8|Palm ×8, Wrist ×5, Finger ×8|
|7 · 90° Barrel, Eventual success|2|0|No intersection at either endpoint, First approach incomplete, Second succeeded|
|8 · 90° Marker cap|4|4|Wrist ×4, Palm ×1|

In trials 3 and 4 the requested region started with zero visible pixels. Motion exposed up to 938 and 316 pixels respectively. The planner still failed to find a path after 16 and 8 checks. Trial 7 recovered after an incomplete approach. Trial 8 exposed 652 pixels but found no plan.

Offline mesh tests found pregrasp intersections with known occluders. They identify geometric conflicts in the poses that were checked. They do not establish that every possible approach was blocked. Testing a new wrist orientation or grasp is a separate intervention from acquiring another image.
