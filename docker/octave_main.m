% docker/octave_main.m -- runs upstream matlab_examples/main.m headless in Octave.
% Figures are invisible (gnuplot toolkit) and the final figure is saved as PNG.
warning('off', 'all');
graphics_toolkit('gnuplot');
set(0, 'defaultfigurevisible', 'off');
addpath('/idcol/matlab_examples');
addpath('/idcol/mex');
addpath('/idcol/docker/octave_compat');  % lighting('phong') shim (added last = first on path)
run('/idcol/matlab_examples/main.m');
outpng = getenv('IDCOL_PNG');
if isempty(outpng), outpng = '/tmp/idcol_matlab_main.png'; end
print(gcf, outpng, '-dpngcairo');  % gnuplot terminal, no Ghostscript needed
printf('[octave] saved figure to %s\n', outpng);
printf('[octave] converged=%d alpha=%.6f\n', out.converged, out.alpha);
