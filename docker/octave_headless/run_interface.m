% Run the upstream interface_octave.m headless and save its figures as PNG.
addpath('/vbm/docker/octave_headless', '-begin');
graphics_toolkit('gnuplot');
set(0, 'defaultfigurevisible', 'off');
cd('/vbm');
interface_octave;
figs = sort(findall(0, 'type', 'figure'));
mkdir('/vbm/results');
for k = 1:numel(figs)
  print(figs(k), sprintf('/vbm/results/octave_fig%d.png', double(figs(k))), '-dpng', '-r80');
end
printf('[octave] interface_octave.m finished, %d figures saved\n', numel(figs));
