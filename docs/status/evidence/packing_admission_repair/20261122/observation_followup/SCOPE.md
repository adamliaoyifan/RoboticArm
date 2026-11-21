# 既有归档的观测因果补查

沿用Q-20261121-6原八小时定位范围，产品与此前封存证据不变；不重发live，不写地图，不运行原生integrate，不调用准入。该分析不是对既有超额采集的追认。

目标：按snapshot的epoch/geometry/config/map revision/observed revision/last acquisition stamp切分归档receipt和实测点云，辨别光学零计数及真实释放unknown体积的射线覆盖。缺少精确服务端输入关联时仅报告几何兼容，不推断历史唯一更新。

静态读取最多10min、单进程、2GiB RSS目标，逐帧结果保存；若需要新增积分、准入或动作则停止，不从旧预算借用。所有新输出仅在本目录，不覆盖engineering/的16883项封存证据。

判定：输出每sensor、每时间队列的receipt数、raw/accepted/free/hit/changed计数及云关联；光学正计数与零计数的独立几何对照。射线与真实几何相交仅作为诊断，不直接改图；没有同输入原生确认时不能把统计差异称为产品缺陷。
