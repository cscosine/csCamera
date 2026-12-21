# csCamera

Camera models in C++ on Eigen: pinhole and Mei, with OpenCV-style distortion

<!-- cs-template:begin (this block is owned by cs-project-template: do not edit; the rest of the file is the project's) -->
## Getting started

csCamera is built by the project that consumes it: no setup or build CI of its own. Formatting and checks:
`pre-commit install` once, then `pre-commit run --all-files` (also run by `.github/workflows/checks.yml`).

The shared files (setup, checks, CI, agent rules) come from
[cs-project-template](https://github.com/cscosine/cs-project-template); to bring them to its latest version, on a
branch: `copier update --defaults`.

## Working in VS Code

```bash
./open-code.sh [filter]       # Windows: .\open-code.ps1 [filter]
```

It opens VS Code on a build made by the project that builds csCamera; the filter, a part of its name (`gcc`),
chooses among several. For the first time in a window, the tests and the debugger refer to
[Working in VS Code](https://github.com/cscosine/cs-project-template/blob/main/docs/vscode.md).
<!-- cs-template:end -->

Camera models for C++17, on Eigen3: the pinhole model (`Camera<T>`) and the Mei / unified model (`CameraMei<T>`), with
an optional OpenCV-style distortion model (`CameraDistortionModel<T>`: rational, tangential, thin prism). Projection
and unprojection with analytic Jacobians, for float and double.

Built and released as part of [csfoundation](https://github.com/cscosine/csfoundation), with
[csCMake](https://github.com/cscosine/csCMake).

## Sample

[`sample/`](sample/) shows how the library is used. It is built with the library, and it is a csCMake project of its own:
csfoundation builds it alone, on a clean machine, against the package just made, and starts it on another one.
