"""从完整运行记录生成逐项数值附录。运行 python -B build_tables.py --check 校验。"""
import argparse
import json
from pathlib import Path
from statistics import mean
from compare_navigation import compare
from replay_navigation import replay

ROOT = Path(__file__).resolve().parent
SRC = ROOT / 'results/navigation'
DST = ROOT / 'docs/tables.md'
POLICY = dict(fixed='固定', adaptive='联合', slow='低速', matched='中速',
              speed='仅限速', inflate='仅膨胀')
FAULT = dict(clean='正常', noise='噪声', bias='偏差', loss='丢帧', delay='延迟', outage='断流')
PLANNER = {'navfn/mppi':'Navfn + MPPI', 'rrt/mppi':'RRT* + MPPI', 'navfn/dwb':'Navfn + DWB'}
ROUTE = {'standard':'直行','closure':'占道','door':'穿门','hold-a':'留出 A','hold-b':'留出 B'}
ABSENT = '—'


def f(v, digits=3):
    if v is None:
        return ABSENT
    if isinstance(v,bool):
        return '是' if v else '否'
    if isinstance(v,float):
        return format(v,'.%df'%digits)
    return str(v)


def seq(v, digits=2):
    return ABSENT if v is None else ' / '.join(f(x,digits) for x in v)


def render(data):
    a=data['records']
    s=compare(data)
    if s!=data['summary']:
        raise ValueError('重算与存档不符')
    ids={r['id']:f'{i:02}' for i,r in enumerate(a,1)}
    def code(r):
        return ids[r['id']]
    def title(r):
        return r['scene']+' '+ROUTE[r['mission']]+' · '+str(r['seed'])
    def algo(r):
        return PLANNER[r['planner']+'/'+r['controller']]
    lines=[]
    def para(t):
        lines.extend([t,''])
    def table(cols,rows):
        header=cols.split()
        lines.append('| '+' | '.join(header)+' |')
        lines.append('|'+'---|'*len(header))
        for row in rows:
            if len(row)!=len(header):
                raise ValueError((header,row))
            lines.append('| '+' | '.join(map(f,row))+' |')
        lines.append('')

    para('# 逐次结果与配对差')
    para('从[冻结计划](../results/navigation/plan.json)和[逐次证据](../results/navigation/records.json)复算。仓库根目录执行 `python3 -B build_tables.py --check` 可核验本页。编号按计划顺序从 01 到 58 排列，跨表一致。— 表示缺测或不适用，0 表示有记录且为零。以下秒数默认使用仿真时钟，数值先汇总后舍入。')
    para('**怎样看这组结果**　联合调节比固定策略多成功的一次对应固定策略启动超时。去掉这整个不完整的触发组，两者都是 2/5。三组留出任务中，联合调节均记录了接触。数据不支持将成功数的差异归因于安全性提高。')
    para('[规划器](#规划器) · [单因素退化](#单因素退化) · [策略消融](#策略消融) · [逐次判定](#逐次判定) · [规划与净空](#规划与净空) · [定位与恢复](#定位与恢复) · [控制触发](#控制触发) · [时钟与实时性](#时钟与实时性) · [时延与间隔](#时延与间隔)')
    para('每组第一行为参照。成功均时仅取通过的任务。全组均时给每次失败计 75 秒。增、失分别统计只有当前方法成功、只有参照成功的组数。共同成功列出数量及两法耗时均值之差和比值，方向为当前减参照、当前除以参照。派发差和派发比使用旁路校正时间，仅供敏感性分析。组数很少，展示全部配对，不把连续采样当作独立重复。')
    def summary(key,labels):
        stats=s[key]
        table('方法 成功 接触 超时 成功均时 全组均时 全组差 增/失 共同成功 共同差 共同比 派发差 派发比',
              [(labels[k],f"{v['success']}/{v['n']}",v['contacts'],v['timed_out'],v['success_s'],
                v['penalized_s'],v['paired_penalty_s'],seq([v['gain'],v['lost']]),v['common'],
                v['paired_diff_s'],v['paired_ratio'],v['dispatch_diff_s'],v['dispatch_ratio'])
               for k,v in stats.items()])
    def matrix(rows,label,levels,get):
        groups={}
        for r in rows:
            g=groups.setdefault(title(r)+' · '+(FAULT[r['fault']] if label!='退化' else ''),{})
            k=get(r)
            if k in g:
                raise ValueError(r['id'])
            tags='过' if r['success'] else '接触' if r['contact'] else '超时' if r['timeout_goal'] or r['timeout_wall'] else '未过'
            g[k]=code(r)+' '+tags+' '+f(r.get('duration'))
        table('地图与种子 '+' '.join(t.replace(' ','') for t in levels.values()),
              [[name.rstrip(' ·')]+[group[k] for k in levels] for name,group in groups.items()])
    para('## 规划器')
    para('每格依次为编号、判定、任务记录耗时。三种配置在同一地图、路线、种子和正常观测条件下配对。04、14、17 号 Navfn + MPPI 均有取消记录，其中 14 和 17 未记录恢复请求，故成功次数不足以说明全局规划器优劣。')
    plan=[r for r in a if r['block']=='plan']
    matrix([r for r in plan if r['fault']=='clean'],'规划',PLANNER,lambda r:r['planner']+'/'+r['controller'])
    summary('planners',PLANNER)
    para('## 单因素退化')
    para('只比较 M01 的 Navfn + MPPI。01 和 14 复用上表的正常基准，不额外增加试验数。正常组有一次未通过，不能据此推断加噪能改善导航。')
    matrix([r for r in plan if r['scene']=='M01' and algo(r)==PLANNER['navfn/mppi']],'退化',FAULT,lambda r:r['fault'])
    summary('degradation',FAULT)
    para('## 策略消融')
    para('均采用 Navfn + MPPI。固定、低速、中速分别将线速度上限设为 0.44、0.24、0.34 米/秒。中速只是固定档位，实际车速未必与联合策略相同。仅限速和仅膨胀各保留一个调节量。')
    study=[r for r in a if r['block']=='study']
    matrix(study,'策略',POLICY,lambda r:r['strategy'])
    summary('policies',POLICY)
    para('六组全计入时，联合比固定净增一组，共同成功的两组平均耗时增加约 4.7%，惩罚均时降低，接触次数按任务计持平。虽满足数值条件，23 未进入运动阶段，无法确认策略作用。以下分层将三组留出任务单列，并展示去掉种子 127 整组后的敏感性结果。')
    strat=[]
    for k,label in POLICY.items():
        runs=[r for r in study if r['strategy']==k]
        held=[r for r in runs if r['scene']=='M03']
        active=s['fully_triggered_only'][k]
        strat.append([label,sum(r['success'] for r in held),sum(r['contact'] for r in held),
                      mean(r['penalty'] for r in held),active['success'],active['contacts'],active['penalized_s']])
    table('策略 留出成功/3 留出接触/3 留出惩罚均时 完整触发成功/5 完整触发接触/5 完整触发惩罚均时',strat)
    para('## 逐次判定')
    para('客户端状态按原始返回值列示。UNKNOWN 未确认到达，SUCCEEDED 仍需复核 0.30 米和 0.30 弧度容差、停稳、接触、时限和退出码。停稳要求末 0.5 秒至少五帧且每帧线角速度绝对值均小于 0.01。26 样本不足。接触采样数不能解释为事故次数。首触采用仿真绝对时刻。超时分目标与整次墙钟，整次耗时含启动与退出。')
    rows=[]
    for r in a:
        audit=r.get('scan',{})
        goal=audit.get('goals',[{}])[0]
        rows.append([code(r),title(r),FAULT[r['fault']],algo(r) if r['block']=='plan' else POLICY[r['strategy']],
                     r.get('return_state','未派发'),seq([r['exit'],r['client']]),goal.get('position_error_m'),
                     goal.get('angle_error_rad'),len(r['witness']['tail']) if r['witness'] else None,
                     audit.get('stopped'),r['samples'],(r['first_contact'] or {}).get('t'),
                     '墙钟' if r['timeout_wall'] else '目标' if r['timeout_goal'] else '无',
                     r['success'],r['penalty'],r['elapsed']])
    table('编号 路线与种子 观测 配置 状态 进程/客户端 位置米 航向弧度 末窗帧 停稳 接触采样 首触 超时 通过 计分秒 整次墙钟秒',rows)
    para('缺测单列。14、17 缺有效协方差样本，23 缺任务窗口。原始记录按任务分组，不将整段无记录填为零秒。')
    table('编号 缺测项',[(code(r),'、'.join(r['issues'])) for r in a if r['issues']])
    para('## 规划与净空')
    para('首路延迟从发目标至旁路收到首条至少两点的计划，包含通信。长度和累计绝对转角按每次非退化路径发布计算，列中位、P95、最大值。越接近终点，剩余路径一般越短。额外发布数为有效路径数减目标数后下限取零，含周期性更新。规划失败与无进展为日志匹配次数。轨迹长度取真值。最小净空按车体中心到障碍轮廓距离扣除 0.26 米，负值表示圆形包络相交，实际接触查上表。')
    rows=[]
    for r in a:
        t=r.get('timing',{})
        rows.append([code(r),t.get('first_path_wall_ms'),t.get('plans'),t.get('extra_plans'),
                     r.get('global_failures'),r.get('progress_failures'),seq(t.get('path_length_m'),3),
                     seq(t.get('turn_sum_rad'),3),t.get('travel_m'),t.get('min_circle_clearance_m')])
    table('编号 首路毫秒 计划数 额外发布 规划失败 无进展 路长米 转角弧度 行驶米 净空米',rows)
    para('## 定位与恢复')
    para('记录首条非零运动指令后触发的扫描数、丢帧和中位等待。定位 RMSE 用已配对的 AMCL 位置与最近时刻真值计算。协方差检查另取任务开始后、真值覆盖内的正定样本并插值真值。分散度为平面位置协方差迹的平方根，列 P10、中位、P90。NEES 为误差的归一化平方，覆盖为落在名义 95% 椭圆内的比例，相关为分散度与误差模长的样本相关。样本相关性随运行变化，不能直接用分散度代替真实误差。')
    rows=[]
    for r in a:
        t=r.get('scan',{})
        c=r.get('consistency',{})
        rows.append([code(r),r['triggered'],t.get('scan_count'),t.get('dropped'),t.get('median_hold_s'),
                     t.get('amcl_samples'),t.get('amcl_position_rmse_m'),c.get('n'),c.get('invalid'),
                     seq(c.get('trace_root_quantiles_m'),3),c.get('mean_nees'),c.get('ellipse95'),c.get('correlation')])
    table('编号 已触发 扫描数 丢帧 等待秒 定位数 位置RMSE米 正定数 剔除数 分散度米 NEES均值 覆盖 相关',rows)
    para('以下只列有取消记录的任务。恢复时长从取消到记录恢复请求，未记录请求时保持缺测。正常观测下也触发了取消，可能与启动积压有关。恢复请求不保证最终成功。')
    rows=[]
    for r in a:
        if 'recovery' in r:
            e=r['recovery']
            rows.append([code(r),FAULT[r['fault']],e['last_scan'],e['cancelled'],e.get('first_fresh'),
                         e.get('localization_time'),e.get('resume'),r.get('recovery_s'),r['success']])
    table('编号 观测 上次扫描 取消 新扫描 定位更新 恢复请求 恢复时长 通过',rows)
    para('## 控制触发')
    para('只列 36 次策略试验。从任务起点起统计，包含停车阶段。四类触发计数只取通过失联检查的控制周期。即使使用固定策略也会计算触发等级。限速占比为输入线速度绝对值高于当时上限的周期比例。膨胀半径为请求值，双图失配秒数覆盖任一代价地图已确认半径与请求值不同的时段。参数服务应答不代表规划器已消费新地图。')
    rows=[]
    for r in study:
        g=r.get('gate',{})
        c=g.get('usable_trigger_counts',{})
        rows.append([code(r),r['seed'],POLICY[r['strategy']],g.get('commands'),c.get('neither'),c.get('age'),
                     c.get('spread'),c.get('both'),seq(g.get('limits')),g.get('active_cap_fraction'),
                     seq(g.get('radius')),g.get('change_acks'),g.get('failed_acks'),g.get('mismatch_s')])
    table('编号 种子 策略 周期 均无 仅年龄 仅分散 双触发 上限米每秒 限速占比 半径米 应答 失败 失配秒',rows)
    para('## 时钟与实时性')
    para('起点取客户端记录，偏移为按发送目标的单调墙钟插值得到的仿真时刻减去记录起点。派发时长从插值时刻至返回。两者只改变观察窗口。正式计分仍用原窗口。墙钟为原任务窗口对应的真实秒数，RTF 为仿真秒数除以墙钟秒数。频率均按仿真 / 墙钟列示，单位 Hz。控制为局部速度话题，驱动为底层命令，定位只取 AMCL 更新。')
    para('基础门槛要求 RTF 至少 0.9，控制、驱动、定位双频率分别至少 10、20、10 Hz。正式基础检查只取 01、14，两次未同时达到。其余行按同一门槛描述，不作为替代。')
    rows=[]
    for r in a:
        t=r.get('timing',{})
        d=r.get('dispatch',{})
        def rate(name):
            topic=t.get('topics',{}).get(name)
            return seq([topic['hz_sim'],topic['hz_wall']]) if topic else None
        rows.append([code(r),t.get('start_sim'),d.get('start_lag_s'),r.get('duration'),d.get('duration'),
                     t.get('wall_s'),f(t.get('rtf'),5),rate('cmd_vel_nav'),rate('drive_cmd'),
                     rate('amcl_pose'),rate('tf_map'),r.get('realtime')])
    table('编号 起点 偏移 记录时长 派发时长 墙钟 RTF 控制 驱动 定位 地图变换 达门槛',rows)
    para('## 时延与间隔')
    para('每格依次为中位、P95 和最大值，单位毫秒。年龄为旁路接收时仿真时钟减消息时戳，保留符号。间隔为连续接收事件的墙钟差。间隔长可能来自停车、恢复或发布中断，不能直接推算单次求解时间。')
    rows=[]
    for r in a:
        topics=r.get('timing',{}).get('topics',{})
        ages=[seq(topics.get(k,{}).get('signed_stamp_age_ms')) for k in ('scan','amcl_pose')]
        gaps=[seq(topics.get(k,{}).get('wall_gap_ms')) for k in ('scan','amcl_pose','cmd_vel_nav','drive_cmd','plan')]
        rows.append([code(r),*ages,*gaps])
    table('编号 扫描年龄 定位年龄 扫描间隔 定位间隔 控制间隔 驱动间隔 路径间隔',rows)
    return '\n'.join(lines).rstrip()+'\n'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true',help='只检查已生成的数值附录')
    args=parser.parse_args()
    replay()
    content=render(json.loads((SRC/'records.json').read_bytes())).encode()
    if args.check:
        if content!=DST.read_bytes():
            raise SystemExit('附录与运行证据不符')
    else:
        DST.write_bytes(content)
    print('逐次附录已核对')
