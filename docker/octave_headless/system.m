function varargout = system(varargin)
  % headless replication shim: interface_octave.m ignores the exit status of
  % its system('./vbm') call; stop with an error if ./vbm fails. Other
  % commands (Octave's own calls to gnuplot and gs) are passed on unchanged.
  out = cell(1, max(nargout, 1));
  [out{:}] = builtin('system', varargin{:});
  if strcmp(varargin{1}, './vbm')
    printf('[octave] ./vbm exit status %d\n', out{1});
    if out{1} != 0
      error('./vbm failed with exit status %d', out{1});
    end
  end
  varargout = out(1:nargout);
end
