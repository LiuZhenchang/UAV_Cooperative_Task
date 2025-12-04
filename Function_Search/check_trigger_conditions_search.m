function [trigger_flag, trigger_type] = check_trigger_conditions_search(i,UAV)
    
    trigger_flag = false;
    trigger_type = 'none';
    uav=UAV(i);

%当触发时，所有标志位都要初始化
    %条件0: 首次的触发
    if uav.trigger_interval_step==0
        trigger_flag = true;
        trigger_type = 'first';
    end
    
    % 条件1: 强制时间触发（保底机制）
    if uav.trigger_interval_step >= uav.param_GA.gene_length
        trigger_flag = true;
        trigger_type = 'time_forced';
    end
    
    % 条件2: 发现高概率区域时触发(隐含协同搜索的触发)
    if uav.max_proba>0.5
        trigger_flag = true;
        trigger_type = 'high_tar_probability';
    end
    uav.max_proba=0;

    %条件3: 避撞触发
    if J_C_trig(uav)
        trigger_flag = true;
        trigger_type = 'APF';
    end

    %条件4: 超出地图边界
    if uav.boundary_flag==1
        trigger_flag = true;
        trigger_type = 'boundary';
    end
    uav.boundary_flag=0;

    %条件5: 支援触发
    if uav.TAR_id~=0
        trigger_flag = true;
        trigger_type = 'assistance';
    end

end