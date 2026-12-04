import matlab.engine
import os

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

eng = matlab.engine.start_matlab()

try:
    eng.cd(MODEL_DIR, nargout=0)
    eng.load_system("ClosedLoop_MPC", nargout=0)

    eng.eval("""
    model = 'ClosedLoop_MPC';

    blocks = {
        'Step';
        'Integrator';
        'Integrator1';
        'MATLAB Function';
        'MATLAB Function1';
        'Unit Delay';
        'Zero-Order Hold';
        'Zero-Order Hold1';
        'Zero-Order Hold2'
    };

    fprintf('\\n========== EXACT SIGNAL CONNECTIONS ==========\\n');

    for k = 1:length(blocks)

        block = [model '/' blocks{k}];

        fprintf('\\nBLOCK: %s\\n', block);

        ph = get_param(block, 'PortHandles');

        % INPUT PORTS
        for j = 1:length(ph.Inport)

            line = get_param(ph.Inport(j), 'Line');

            if line == -1
                fprintf('  INPUT %d: UNCONNECTED\\n', j);
                continue;
            end

            srcHandle = get_param(line, 'SrcBlockHandle');
            srcPort = get_param(line, 'SrcPortHandle');

            if srcHandle ~= -1
                srcName = getfullname(srcHandle);
                srcPortNumber = get_param(srcPort, 'PortNumber');

                fprintf('  INPUT %d <- %s (output %s)\\n', ...
                    j, srcName, string(srcPortNumber));
            end
        end

        % OUTPUT PORTS
        for j = 1:length(ph.Outport)

            line = get_param(ph.Outport(j), 'Line');

            if line == -1
                fprintf('  OUTPUT %d: UNCONNECTED\\n', j);
                continue;
            end

            dstHandles = get_param(line, 'DstBlockHandle');
            dstPorts = get_param(line, 'DstPortHandle');

            for m = 1:numel(dstHandles)

                if dstHandles(m) == -1
                    continue;
                end

                dstName = getfullname(dstHandles(m));
                dstPortNumber = get_param(dstPorts(m), 'PortNumber');

                fprintf('  OUTPUT %d -> %s (input %s)\\n', ...
                    j, dstName, string(dstPortNumber));
            end
        end
    end

    """, nargout=0)

finally:
    eng.quit()

print("\\nConnection inspection completed.")