function [E dist t] = f_p_acc_dec(v_cur, v_tmp)

    a_max = 1.0;
    t_step = 0.25;

    v_obs_acc = [0.969268186295255,1.96576370837936,3.84175898134688,5.74668946920745,7.55104106267284];
    w_obs_acc = [370.648273842957,392.849120666344,436.289689422332,485.590032162929,549.738415510365];
    
    v_obs_dec = [9.44382836867429,8.15484734681923,6.36933077298654,4.31293432079980,2.21376575208177];
    w_obs_dec = [540.659261064148,493.113027564475,438.973556674441,399.595226756117,374.709327082997];
    
    E = 0;
    v_diff = v_tmp - v_cur;
    t_diff = v_diff/a_max;
    step_max = fix(abs(t_diff)/t_step);
    dist = 0;
    t  = step_max * t_step;
    w_prev = interp1(v_obs_acc,w_obs_acc,v_cur,'pchip','extrap');
    
    if step_max == 0
        E = 0;
        dist = 0;
    else
        if v_diff > 0 % for acceleration
            sign = 1;
        else
            sign = -1;
        end
        for i=1:1:step_max          
            v = v_cur + sign * (i * t_step) * a_max;
            w = interp1(v_obs_acc,w_obs_acc,v,'pchip','extrap');
            E = E + t_step * (w+w_prev)/2.0;
            dist = dist + v * t_step;
            w_prev = w;
        end
    end
end