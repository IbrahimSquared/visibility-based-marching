#!/bin/sh
# Make the bundled MATLAB MEX fast marching (fast_marching/functions/msfm2d.c)
# work under Octave's 64-bit mwSize: the source stores the image size in
# `mwSize dims[2]` but passes it to helpers declared with `int *dims`, so with
# 64-bit mwSize dims[1] reads as 0 and the march stops after the seed (all -1).
# Operates on a copy in $1 (default /opt/msfm); upstream files are not touched.
set -e
D=${1:-/opt/msfm}
sed -i 's/^    mwSize dims\[2\];/    int dims[2]; mwSize dimsm[2];/' $D/msfm2d.c
sed -i 's/dims\[0\]=dims_c\[0\]; dims\[1\]=dims_c\[1\];/dims[0]=dims_c[0]; dims[1]=dims_c[1]; dimsm[0]=dims_c[0]; dimsm[1]=dims_c[1];/' $D/msfm2d.c
sed -i 's/mxCreateNumericArray(2, dims, /mxCreateNumericArray(2, dimsm, /g' $D/msfm2d.c
grep -q 'int dims\[2\]; mwSize dimsm' $D/msfm2d.c
