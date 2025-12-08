# Primary Housing Subtraction Timeout

## Description

This branch is setup to highlight issues around a more complex subtraction situation.  The crux of the issue is in `housing.kcl`, towards the bottom, with the two available `subtract` calls:
```
|> subtract(tools = [planet_carrier_cutouts, drive_lug_cutout, smooth_ring, upper_spline_smooth_cutout, oil_port_cutout])
// vs
|> subtract(tools = [planet_carrier_cutouts, drive_lug_cutout, smooth_ring, upper_spline_smooth_cutout, outer_groove_cutout, oil_port_cutout])
```
By adding the `outer_groove_cutout`, the build is unable to finish.  The behavior is different from some other situations I've gotten into where subtraction is invalid, my guess is that I'm hitting a timeout in the solver

## Model
### Pre-subtract
Below is the model rendered without the subtractions
![Model Unsubtracted](../../images/housing_color_coded.png)


### Post-subtract working
Here is the model with some of the subtractions applied, and the remaining subtraction tool that breaks the build color coded
![Model Subtracted](../../images/housing_red_ring.png)
