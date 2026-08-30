function varargout = mlog(action, ch, t, v)
%MLOG  In-process channel logger, immune to release-specific Simulink
%      logging changes.
%
%   mlog('add',   ch, t, v)   append row [t, v(:)'] to channel ch
%   mlog('reset')             clear all channels
%   mlog('channels')          cellstr of channel names
%   d = mlog('get', ch)       matrix [t, v...] for channel ch ([] if none)
%   mlog('write', file)       save all channels to file as a struct
%   mlog('load',  file)       re-load a saved channel set into the buffer
%
%   Called from the Simulink camera/mission blocks at every tick; the
%   persistent buffer survives the sim so the caller can dump it after.
    persistent B
    if isempty(B), B = struct(); end
    switch lower(action)
        case 'add'
            row = [t, v(:).'];
            if isfield(B, ch)
                B.(ch)(end+1, :) = row;
            else
                B.(ch) = row;
            end
            varargout{1} = [];
        case 'get'
            if isfield(B, ch), varargout{1} = B.(ch);
            else,              varargout{1} = zeros(0, numel(t)+1);
            end
        case 'channels'
            varargout{1} = fieldnames(B);
        case 'reset'
            B = struct();
            varargout{1} = [];
        case 'write'
            if nargin >= 4 && ischar(v)
                S = B; save(v, 'S');
            else
                S = B; save(ch, 'S');
            end
            varargout{1} = [];
        case 'load'
            S = load(ch); B = S.S;
            varargout{1} = [];
    end
end
