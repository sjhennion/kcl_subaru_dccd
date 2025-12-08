# 2D Subtraction

## Description
There seems to be an issue with 2D subtraction, such that my expectation is subtracting `sketchB` from `sketchA` will result in the removal of any intersection of `sketchA` and `sketchB`, leaving only the remains of `sketchA`, whereas the actual result is that the intersection of `sketchA` and `sketchB` is removed, leaving the rest of both `sketchA` and `sketchB`.

## Example
### 2D
This KCL produces the image that follows:
```
cutouts = startSketchOn(offsetPlane(XY, offset = 10))
|> circle(center = [0, 5], diameter = 1)
|> patternCircular2d(instances = 10, 
  center = [0, 0],
  arcDegrees = 360)

ring = startSketchOn(offsetPlane(XY, offset = 10))
|> circle(center = [0, 0], diameter = 12)
|> subtract2d(tool = circle(center = [0, 0], diameter = 10))

fn consume_cutout(@i, accum) {
  return accum |> subtract2d(tool = i)
}

reduce(cutouts, initial = ring, f = consume_cutout)
```
![2D Subtraction](../../images/2d_subtract_error.png)

### 3D
Here, the 3D version of the same code produces the desired result
```
cutouts = startSketchOn(offsetPlane(XY, offset = 10))
|> circle(center = [0, 5], diameter = 1)
|> patternCircular2d(instances = 10, 
  center = [0, 0],
  arcDegrees = 360)
|> extrude(length = 1)

ring = startSketchOn(offsetPlane(XY, offset = 10))
|> circle(center = [0, 0], diameter = 12)
|> subtract2d(tool = circle(center = [0, 0], diameter = 10))
|> extrude(length = 1)

fn consume_cutout(@i, accum) {
  return accum |> subtract(tools = [i])
}

reduce(cutouts, initial = ring, f = consume_cutout)
```
![3D Subtraction](../../images/3d_subtract_work.png)
