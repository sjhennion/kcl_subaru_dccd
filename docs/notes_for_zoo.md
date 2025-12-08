# Notes for Zoo

## Issues
These are the issues I've written a document for
- [Subtraction Complexity](https://github.com/sjhennion/kcl_subaru_dccd/blob/main/docs/issues/subtraction_complexity.md)
- [2D Subtraction](https://github.com/sjhennion/kcl_subaru_dccd/blob/main/docs/issues/2d_subtraction.md)

## Random Findings
### Intersections 
Intersections don't seem to work where (some? one?) face(s) of the two solids are perfectly flush.  Usually just bumping them out by a small buffer fixes the error and give the desired behavior.

### 2D
My assumption coming into ZDS cold was to do as much as I could in 2D as possible, and then extrude/revolve/etc. into 3D only when necessary.  However, the subtractions don't seem to work in 2D.  There's an example of this in [2D Subtractions](https://github.com/sjhennion/kcl_subaru_dccd/tree/2d-subtraction)

## Questions
1. What triggers a redraw when nothing is being done?  I'll find it redrawing if I leave the window idle/out of focus for too long.  My guess here is that the backend holds state for every active session (which isn't cheap) and therefore stale sessions are dropped.
2. Following up from (1), leaving ZDS running in the background for too long seems to leave it unresponsive, requiring a full exit and relaunch, a reload won't fix it
3. How much is done when parsing syntax to see if anything meaningful/used changed?  Something that doesn't affect the current solid, like adding a new variable, or a new sketch that doesn't interact with the existing beyond rendering, triggering a full feature tree refresh seems excesssive/wasteful

## Requests
1. What's the right workflow for temporary parts?  I want the ability to turn things on and off quickly without having to have a ton of small one off files, almost like code collapsing.
2. I'd like the ability to pause my interaction with the backend, such that I can make a bunch of changes, and I'm not wasting resources calculating a bunch of intermediary steps that will ultimate be unused.
3. Default function values in KCL would be nice, I find myself wanting them when building out helper functions.
4. I'd like the ability to give export hints.  For example, note the difference in the following two models:
![Mesh Comparison](images/mesh_comparison.png)

It seems that something about the oil port holes on this model's outer face got into some sort of undefined behavior for the generation of the model.  However, once the ring cutout was added, the model is much more sane.  However, if there was a mechanism for providing guidelines on the model, that didn't have any affect on the solid itself, export could be more deterministic.
