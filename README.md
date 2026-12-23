# DeviationCheck for Rhino 9

See how closely a CAD model matches a 3D scan. DeviationCheck colors the surface by distance, gives you clear percentages, and shows where there is no reference data to check against.

![Deviation color map on a rebuilt steering knuckle](docs/images/analysis-model.png)

## Compatibility

| | |
|---|---|
| **Rhino** | Rhino 9 for Windows. Built and tested on 9.2 (9.2.26342.13001) |
| **Rhino 8 and older** | Not supported. It is built against Rhino 9 |
| **Rhino for Mac** | Not supported |

## What it does

| The scan (reference) | The rebuilt model (test item) |
|---|---|
| ![Scan mesh](docs/images/scan.png) | ![CAD model](docs/images/model.png) |

| Color the model: where is it off? | Color the scan: what is missing? |
|---|---|
| ![Model colored by deviation](docs/images/analysis-model.png) | ![Scan colored by deviation](docs/images/analysis-scan.png) |

These pictures compare a scan of about 5 million triangles with a solid of about 2,000 faces, at a tolerance of ±0.1 mm. The first comparison took about 25 seconds on a fast desktop PC, and switching views about 3 seconds.

- Works with any mix of meshes, surfaces, polysurfaces, extrusions and SubDs.
- Measures both ways on every Compare, so a forgotten feature shows up too.
- Marks areas with no reference data, instead of reporting a false error.
- Your own tolerance, limits and colors, remembered between sessions.
- Lit shading, so you can still read the shape under the colors.
- Never changes your objects.

## Install

1. Download `DeviationCheck.rhp` from the [latest release](https://github.com/Ubermeisters/rhino_DeviationCheck/releases/latest) and put it in a folder you will keep. Rhino loads it from there every time.
2. If Windows marks the file as blocked, right-click it, choose **Properties**, tick **Unblock** and press **OK**.
3. Open Rhino 9 and drag the file into the window.
4. Type `DeviationCheck` to open the panel.

You can also build it yourself, see [Building](#building).

## Using it

<img align="right" width="300" alt="The Deviation panel" src="docs/images/panel.png">

1. Pick a **Reference** (usually the scan) and a **Test item** (usually the model). **Use visible objects** takes visible meshes as the reference and everything else as the test item.
2. Set the tolerance and the top and lower limits. Choose your colors if you like.
3. Press **Compare**.
4. Switch **View** between **Color the model** and **Color the scan**.
5. **Label a point** reads the value where you click. **Worst point** zooms to the largest deviation.
6. **Exit color view** brings your normal objects back. **Show colors** returns to the results without measuring again.

### Reading the colors

| Color | Meaning |
|---|---|
| Green | Within tolerance |
| Yellow to red | Plus: the scan is outside the model, so the model is missing material |
| Dark red | Past the top limit |
| Cyan to blue | Minus: the model has extra material |
| Dark navy | Past the lower limit |
| Magenta | No reference data here, so this area is unchecked |

These are the defaults. Every color can be changed.

### Reading the results

- **Model accurate** is how much of the model matches the scan. Magenta areas are left out.
- **Scan covered by model** is how much of the scan the model reproduces. Check this one for missing features, because the model has no surface there to color.

<br clear="right">

## Limits

- CAD surfaces are measured through a fine mesh. The panel shows the error that adds. For SubDs that error is not measured.
- On thin parts, a hole in the scan can show as a deviation instead of magenta, because the nearest scan data is the far side of the part.
- Results do not update by themselves. If an object changes, press **Compare** again.
- This is not certified inspection software.

## Building

You need Rhino 9 in its default folder and the .NET SDK, version 8 or newer. Close Rhino first, because it locks the plugin file.

```
dotnet build src -c Release
```

The plugin is written to `build/DeviationCheck.rhp`.

`src/` holds the Rhino plugin. `core/` holds the measuring engine, which does not depend on Rhino.

## License

MIT. See [LICENSE](LICENSE).
