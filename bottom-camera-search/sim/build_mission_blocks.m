function build_mission_blocks(mdl)
%BUILD_MISSION_BLOCKS  Build (or update) the Camera + Mission wiring.
%
%   Ensures the two-block chain exists in mdl with the current dimensions:
%   adds blocks that are missing, updates parameters in place, and adds any
%   missing lines -- never deletes, so it is safe to run on a clean clone or
%   an already-modified model.  Single source of truth for the model change,
%   shared by tools/apply_mods.m and sim/run_simscape_seed.m.
%
%   Mission state vector is 68 wide (see sim/mission_block.m): output is
%   7 + 68 = 75.
    ensure_block(mdl, 'EtaToVec', 'built-in/BusToVector', {});
    ensure_block(mdl, 'PosSel', 'simulink/Signal Routing/Demux', {'Outputs','[3 3]'});
    ensure_block(mdl, 'CamMux', 'simulink/Signal Routing/Mux', {'Inputs','2'});
    ensure_block(mdl, 'Camera', 'simulink/User-Defined Functions/Interpreted MATLAB Function', ...
        {'MATLABFcn','sim_camera_step(u(1:3), u(4:7))','OutputDimensions','4','SampleTime','0.1'});
    ensure_block(mdl, 'DotToVec', 'built-in/BusToVector', {});
    ensure_block(mdl, 'VelSel', 'simulink/Signal Routing/Demux', {'Outputs','[3 3]'});
    ensure_block(mdl, 'MisMux', 'simulink/Signal Routing/Mux', {'Inputs','5'});
    ensure_block(mdl, 'Mission', 'simulink/User-Defined Functions/Interpreted MATLAB Function', ...
        {'MATLABFcn','mission_slx(u)','OutputDimensions','75','SampleTime','0.1'});
    ensure_block(mdl, 'MisDemux', 'simulink/Signal Routing/Demux', {'Outputs','[7 68]'});
    ensure_block(mdl, 'delaySt', 'simulink/Discrete/Unit Delay', ...
        {'SampleTime','0.1','InitialCondition','zeros(1,68)'});

    ensure_line(mdl, 'Simulator/3', 'EtaToVec/1');
    ensure_line(mdl, 'EtaToVec/1', 'PosSel/1');
    ensure_line(mdl, 'Simulator/4', 'DotToVec/1');
    ensure_line(mdl, 'DotToVec/1', 'VelSel/1');
    ensure_line(mdl, 'PosSel/1', 'CamMux/1');
    ensure_line(mdl, 'Simulator/2', 'CamMux/2');
    ensure_line(mdl, 'CamMux/1', 'Camera/1');
    ensure_line(mdl, 'PosSel/1', 'MisMux/1');
    ensure_line(mdl, 'Simulator/2', 'MisMux/2');
    ensure_line(mdl, 'VelSel/1', 'MisMux/3');
    ensure_line(mdl, 'Camera/1', 'MisMux/4');
    ensure_line(mdl, 'delaySt/1', 'MisMux/5');
    ensure_line(mdl, 'MisMux/1', 'Mission/1');
    ensure_line(mdl, 'Mission/1', 'MisDemux/1');
    ensure_line(mdl, 'MisDemux/1', 'Controller/1');
    ensure_line(mdl, 'MisDemux/2', 'delaySt/1');

    % Constant1 stays in place, disconnected.
    lh = get_param([mdl '/Constant1'],'LineHandles');
    if ~isempty(lh.Outport) && any(lh.Outport > 0)
        delete_line(lh.Outport);
    end
end

function ensure_block(mdl, name, lib, params)
    p = [mdl '/' name];
    if isempty(find_system(mdl,'SearchDepth',1,'Name',name))
        if isempty(params), add_block(lib, p);
        else, add_block(lib, p, params{:}); end
    elseif ~isempty(params)
        set_param(p, params{:});
    end
end

function ensure_line(mdl, src, dst)
    k = strfind(src,'/'); sb = src(1:k(end)-1); sp = str2double(src(k(end)+1:end));
    k = strfind(dst,'/'); db = dst(1:k(end)-1); dp = str2double(dst(k(end)+1:end));
    lh = get_param([mdl '/' db],'LineHandles');
    ok = false;
    if numel(lh.Inport) >= dp && lh.Inport(dp) > 0
        lp = lh.Inport(dp);
        sblk = get_param(lp,'SrcBlockHandle');
        if sblk > 0
            try
                if strcmp(getfullname(sblk), [mdl '/' sb])
                    ph = get_param([mdl '/' sb],'PortHandles');
                    ok = (get_param(lp,'SrcPortHandle') == ph.Outport(sp));
                end
            catch
            end
        end
    end
    if ~ok, add_line(mdl, src, dst); end
end
