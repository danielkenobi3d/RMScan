# Photos to 3D model

Turns a folder of stereo photos from the Quest 3 capture app into a textured 3D
model at real size. It is made for objects of about 20 cm. It runs on a computer,
not on the headset.

## Install

1. Install [Miniforge](https://conda-forge.org/download/).
2. Open "Miniforge Prompt" from the Start menu (a normal terminal on Linux), go to
   this folder and run:

   ```
   conda env create -f environment.yml
   ```

This works on any Windows or Linux computer. If you have an NVIDIA card (GTX 16
series, RTX 20 series or newer, with a current driver), use this instead. It is a
3 GB download, and makes the slowest step run on the card:

   ```
   conda env create -f environment-nvidia.yml
   ```

## Run

```
conda activate rmscan
python scan.py CAPTURE_FOLDER OUTPUT_FOLDER
```

Use `conda activate rmscan-nvidia` for the NVIDIA version.

The output folder then holds:

- `model.glb`: the textured model, in metres. Blender and the Windows 3D viewer open it.
- `model.obj`: the same model with its `.mtl` and texture image.
- `report.json`: the size in mm, and how well the photos fitted together.
- `work`: temporary files and the messages of each step. Safe to delete.

Useful options (`python scan.py --help` lists all):

- `--detail fast` for a quick, coarse try. It loses thin parts and measured 8 mm too
  narrow in our test, so don't judge size by it. `--detail high` uses full-size photos.
- `--keep-table` keeps the surface under the object.
- `--radius 0.3` keeps more around the object. The default is 0.2 m from the point
  that the cameras aim at.

## Taking good photos

- Leave the object still and walk around it. Don't turn the object: the headset's
  positions would then be wrong.
- Take 25 or more shots from 40 to 50 cm away, in one low circle and one high one,
  each overlapping the last.
- Put the object on a newspaper or something else with a busy pattern.
- Keep the light even and constant. If exposure changes between photos, brightness
  steps show in the texture.
- Plain, shiny and see-through objects don't work well.
- The underside isn't scanned.

## Check the size against a ruler

Photos alone don't show size. The script gets it from the known distance between the
headset's two cameras, so a small error in that distance changes the whole model by
the same percentage. Check it once with your headset:

1. Scan an object with a clear straight edge of 15 to 20 cm, such as a box.
2. Measure that edge with a ruler or caliper.
3. Measure the same edge on the model. In Blender, import `model.glb`, choose the
   Measure tool and drag between the two corners. Blender shows metres, so 0.183 is
   183 mm.
4. Divide the ruler length by the model length. If the result is between 0.99 and
   1.01, the size is right to 2 mm on 20 cm.
5. Otherwise pass the result to later scans, for example `--scale-correction 1.013`.
   If it differs from scan to scan, the cause is the photos, not the cameras.

`report.json` also has early signs of a size problem:

- `headset_vs_cameras_percent`: how much the size would change if it came from the
  headset's own movement tracking instead. More than about 2 needs a ruler check.
- `stereo_pair_spread_percent`: how much single photo pairs disagree on the size.

## How it works

1. `capture.py` reads the capture folder. The capture app's README in
   `quest-capture` describes the format (`rmscan-capture`, version 1).
2. `poses.py` finds matching details across the photos with COLMAP and corrects the
   headset's positions with them. If those are too far off, it places the photos
   without them. It then sets the size from the distance between the cameras.
3. `surface.py` measures depth, builds the surface and adds the texture with
   OpenMVS. It also cuts away the table and everything else around the object.

## Tests so far

Not yet tested with photos from a real headset, on Windows or with an NVIDIA card.

### Rendered photos

`tests/make_synthetic.py` renders 48 photos of an object exactly 200 mm wide, with
camera numbers close to a Quest 3's and 3 mm and 0.3 degrees of tracking noise.
Results on a 4-core computer without a graphics card:

| | Normal detail | True value |
|---|---|---|
| Width | 200.2 mm | 200.0 mm |
| Depth | 120.7 mm | 120.5 mm |
| Height | 143.7 mm | 143.8 mm |
| Time | 18 minutes | |

Half of the model's surface is within 0.3 mm of the true surface and 95% within
3.3 mm. The largest errors are where the photos see little, low down and under
overhangs. These are ideal photos: sharp, evenly lit, with exact lens numbers. Expect
larger errors from the headset. `tests/compare.py` does this comparison.

### Real photos

[templeRing](https://vision.middlebury.edu/mview/data/) is a public set of real photos
of a small plaster temple, taken by a camera on a robot arm. `tests/from_middlebury.py`
turns it into a capture folder: neighbouring photos play the left and right camera, and
the same tracking noise is added. The photos are only 640 x 480, so use `--detail high`.

| | Model | Size given with the photos |
|---|---|---|
| Width | 100.3 mm | 101.7 mm |
| Depth | 75.8 mm | 74.5 mm |
| Height | 157.8 mm | 159.6 mm |
| Time | 6 minutes | |

The temple stands on an uneven black cloth. The cut to remove the cloth takes away about
the lowest 3 mm of a model like this one.
