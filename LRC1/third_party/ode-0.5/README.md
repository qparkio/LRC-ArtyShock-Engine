# Open Dynamics Engine 0.5

The single precision island solver and its supporting math are built into both demos under the BSD option. See [LICENSE-BSD.TXT](LICENSE-BSD.TXT).

The source archive is [ode-0.5.tgz](https://sourceforge.net/projects/opende/files/ODE/ODE%20version%200.5/ode-0.5.tgz/download). SHA-256 is `5388c4cd4666f270f18216c90ab6526229c53fdc7e82f93ddb0824e69521df1c`.

This subset uses an x64 config header and CMake. The generated numerical kernels compile as C++ with the same declarations as the solver. It omits the LCP benchmark, uses stderr diagnostics and skips the geometry callback because the SDK performs its own collision queries. The island solver checks inactive indices before indexing offsets. The vehicle model supplies joint rows directly. No external ODE installation is required.
