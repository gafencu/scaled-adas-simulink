function PerceptionControl(cmd)
% Starts/stops Perception_Worker on a parallel worker (model StartFcn/StopFcn).
persistent pf
switch lower(string(cmd))
    case "start"
        if isempty(pf) || ~isvalid(pf) || strcmp(pf.State, 'finished')
            try
                gcp;
                folder = fileparts(mfilename('fullpath'));
                pf = parfeval(@Perception_Worker, 0, folder);
                assignin('base', 'perceptionFuture', pf);
                disp('Perception worker launched (publishing /cones).');
            catch e
                warning('Could not launch perception worker: %s', e.message);
            end
        end
    case "stop"
        try
            if ~isempty(pf) && isvalid(pf), cancel(pf); disp('Perception worker stopped.'); end
        catch
        end
        pf = [];
end
end
