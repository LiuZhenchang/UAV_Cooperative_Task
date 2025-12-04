function [trigger_flag, trigger_type] = check_trigger_conditions_track(i,UAV)
    
    trigger_flag = false;
    trigger_type = 'none';
    uav=UAV(i);

%当触发时，所有标志位都要初始化
    %条件0: 首次的触发
    if uav.trigger_interval_step_track==0
        trigger_flag = true;
        trigger_type = 'first';
    end
    
    % 条件1: 强制时间触发（保底机制）
    if uav.trigger_interval_step_track >= uav.param_GA.gene_length
        trigger_flag = true;
        trigger_type = 'time_forced';
    end

    %条件2: 避撞触发
    if J_C_trig(uav)
        trigger_flag = true;
        trigger_type = 'APF';
    end

    %条件3: 超出地图边界
    if uav.boundary_flag==1
        trigger_flag = true;
        trigger_type = 'boundary';
    end
    uav.boundary_flag=0;

    %条件4: 超出0.6视野范围
    if uav.ellipse_value>0.6
        trigger_flag = true;
        trigger_type = 'gimbal_field';
    end


end