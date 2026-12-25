% msfm_run(speedfile, W, H, sx, sy, usesecond, usecross, outfile)
% Runs the bundled Multistencil Fast Marching (fast_marching/functions/msfm2d.c,
% compiled for Octave with mkoctfile --mex into /opt/msfm) on a W x H speed map stored as
% float64 row-major (row = y), source cell (sx, sy) 0-based (column, row).
% Writes the arrival-time map (float64, row-major) to outfile and prints the time.
function msfm_run(speedfile, W, H, sx, sy, usesecond, usecross, outfile)
  addpath('/opt/msfm');  % Octave MEX build of fast_marching/functions/msfm2d.c
  fid = fopen(speedfile, 'r'); s = fread(fid, W*H, 'double'); fclose(fid);
  S = reshape(s, W, H)';            % S(row, col) = S(y+1, x+1)
  t0 = tic;
  T = msfm2d(S, [sy+1; sx+1], logical(usesecond), logical(usecross));
  el = toc(t0);
  fid = fopen(outfile, 'w'); fwrite(fid, T', 'double'); fclose(fid);
  printf('{"msfm_seconds": %.6f}\n', el);
end
