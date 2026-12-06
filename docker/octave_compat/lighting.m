function lighting(varargin)
% Octave compat shim: MATLAB accepts lighting('phong'); Octave only flat/gouraud/none.
  mode = 'gouraud';
  if nargin >= 1 && ischar(varargin{end}), mode = lower(varargin{end}); end
  if strcmp(mode, 'phong'), mode = 'gouraud'; end
  h = findobj(gca, 'type', 'patch');
  if strcmp(mode, 'none'), set(h, 'FaceLighting', 'none');
  else, set(h, 'FaceLighting', mode); end
end
