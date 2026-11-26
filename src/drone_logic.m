function [ref_x, ref_y, ref_z, ref_yaw,C] = drone_logic(curr_x, curr_y, curr_z, curr_yaw, blue_det, red_area, red_x, red_det, upper_x, upper_y ,lower_x, lower_y ,front_det,left_x,left_y,right_x,right_y,left_det,right_det,red_perimeter )
persistent state cmd_x cmd_y cmd_z cmd_yaw
coder.extrinsic('fprintf');
if isempty(state)
    state = single(0);
    cmd_x = single(curr_x);
    cmd_y = single(curr_y);
    cmd_z = single(curr_z);
    cmd_yaw = single(curr_yaw);
end
% Noul centru pentru o lățime de 100px
center_x = single(20);
v_forward = single(0.0006);
v_lateral = single(0.001);
v_strafe = single(0.0003);
prag_iesire=single(450);
C=single(0);
% Lasă aterizarea la 400 (sau pune-o 500)
stop_area = single(900);
switch state
    case 0 % DECOLARE
        cmd_z = single(-1.1);
        cmd_x = curr_x; cmd_y = curr_y;
        if curr_z < single(-1.0)
            state = single(2);
        end
    % case 1 % SPRE ALBASTRU
    %     cmd_z = single(-1.1);
    %     cmd_y = cmd_y + v_lateral;
    %     if blue_det == single(1)
    %         state = single(2);
    %     end
    case 2 % CENTRARE INITIALĂ
        cmd_z = single(-1.1);
        if red_det == single(0)
            cmd_y = cmd_y - v_lateral;
        else
            eroare_aliniere = center_x - single(red_x);
            if abs(eroare_aliniere) <= single(10)
                cmd_x = curr_x; cmd_y = curr_y; cmd_yaw = curr_yaw;
                state = single(3);
            else
                cmd_y = cmd_y - (single(0.0005) * sign(eroare_aliniere));
            end
        end
    case 3 % MERS ÎNAINTE
        cmd_z = single(-1.1);
        if ~isempty(red_perimeter) && ~isempty(red_area) && red_perimeter > single(0)
            % Formula de circularitate: C = (4 * pi * Area) / (Perimeter^2)
            C = single((4 * pi * red_area) / (red_perimeter^2));
        end
        if C > 0.8 && red_area >= stop_area
            state = single(5);
        elseif red_det == single(1)
            eroare_x = center_x - single(red_x);
            if front_det <= single(30)
                if left_det || right_det && left_det~=right_det
                    cmd_x = curr_x; cmd_y = curr_y;
                    state = single(4);
                    fprintf('am intrat \n');
                end
            else
                dx_body = v_forward;
                dy_body = single(0);
                if abs(eroare_x) > single(5) % Zona moarta mica
                    % Glisare laterala
                    dy_body = -v_strafe * sign(eroare_x);
                    % --- PROBLEMA 1 REPARATĂ (B) ---
                    % Micro-corecție continuă a botului în timp ce merge
                    % Îi permite să se "îndrepte" singură dacă e ușor strâmbă
                    cmd_yaw = cmd_yaw + (single(0.0004) * sign(eroare_x));
                end
                cmd_x = cmd_x + (dx_body * cos(curr_yaw) + dy_body * sin(curr_yaw));
                cmd_y = cmd_y + (-dx_body * sin(curr_yaw) + dy_body * cos(curr_yaw));
            end
            % else
            %     cmd_x = curr_x; cmd_y = curr_y;
            %     state = single(4);
        end
    case 4 % ROTIRE LA COLȚ
        cmd_z = single(-1.1);
        C_pct=[upper_x,upper_y];
        A_pct=[lower_x,20+lower_y];
        b=A_pct-C_pct;
        b_lat=norm(b);
        if C > 0.8 && red_area >= stop_area
            state = single(5);
        end
        if(left_det)
            B_pct=[-5+left_x,left_y];
            a=C_pct-B_pct;
            c=A_pct-B_pct;
            a_lat=norm(a);
            c_lat=norm(c);
            angle=acos((c_lat^2 + b_lat^2 -a_lat^2)/(2*c_lat*b_lat));
            cmd_yaw=curr_yaw+0.5*angle;
            if (front_det >= prag_iesire*abs(angle/pi) ) || (left_det==single(0) && right_det==single(0))
                state=single(3);
                fprintf('am iesit din stanga \n');
            end
            % if left_det==single(0)
            %     if right_det==single(0)
            %         state=single(3);
            %     else
            %        cmd_yaw=curr_yaw-angle*0.02;
            %     end
            % else
            %     cmd_yaw=curr_yaw+angle*0.02;
            % end
        elseif(right_det)
            B_pct=[right_x+35,right_y];
            a=C_pct-B_pct;
            c=A_pct-B_pct;
            a_lat=norm(a);
            c_lat=norm(c);
            angle=acos((c_lat^2 + b_lat^2 -a_lat^2)/(2*c_lat*b_lat));
            cmd_yaw=curr_yaw-0.5*angle;
            if (front_det >= prag_iesire*abs(angle/pi) )  || (left_det==single(0) && right_det==single(0))
                state=single(3);
                fprintf('am iesit din dreapta \n');
            end
            % if left_det==single(0)
            %     if right_det==single(0)
            %         state=single(3);
            %     else
            %        cmd_yaw=curr_yaw+angle*0.02;
            %     end
            % else
            %     cmd_yaw=curr_yaw-angle*0.02;
            % end
        else
            state=single(3);
        end
    case 5 % ATERIZARE
        cmd_z = single(0);
        cmd_x = curr_x; cmd_y = curr_y;
end
ref_x = cmd_x;
ref_y = cmd_y;
ref_z = cmd_z;
ref_yaw = cmd_yaw;
end