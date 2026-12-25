import { $, $$, config } from './state.js';
import { customRecordingRules } from './recording.js';

export const headsetCameraSlots = [
  ['head', '头部相机'], ['overhead', '俯视相机'],
  ['d405_left', '左腕相机'], ['d405_right', '右腕相机'],
];
export function cameraStreams(sourceConfig = config) {
  const camera=sourceConfig?.camera||{};
  const existing=camera.streams||[];
  if(existing.length>=4)return existing;
  const defaults=headsetCameraSlots.map(([id,name],index)=>({
    id,name,enabled:index===0&&Boolean(camera.enabled),
    topic:index===0?(camera.custom_topic||camera.topic||'/observation/cameras/head/color/compressed'):`/observation/cameras/${id}/color/compressed`,
    width:camera.width||640,height:camera.height||400,fps:camera.fps||30,codec:camera.codec||'H264',
  }));
  return [...existing,...defaults.filter(item=>!existing.some(stream=>stream.id===item.id))].slice(0,4);
}
export function projectionTopicChoices() {
  return customRecordingRules().filter(item=>
    ['sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage'].includes(item.type));
}
export function renderCameraTopicOptions() {
  // Refresh choices after the custom-topic list changes, keeping pending picks.
  const pending=new Map($$('[data-camera-select]').map(select=>[select.dataset.cameraSelect,select.value]));
  const codecs=new Map($$('[data-camera-codec]').map(select=>[select.dataset.cameraCodec,select.value]));
  renderCameraStreams(pending,codecs);
}
export function renderCameraStreams(pending=new Map(),codecs=new Map()) {
  const container=$('#cameraStreamCards');if(!container)return;
  container.textContent='';
  const choices=projectionTopicChoices();
  for(const [index,stream] of cameraStreams().entries()) {
    const row=document.createElement('tr');
    const number=document.createElement('td');number.textContent=`${index+1}号相机`;
    const topicCell=document.createElement('td');
    const select=document.createElement('select');select.dataset.cameraSelect=stream.id;
    select.setAttribute('aria-label',`${index+1}号相机图像话题`);
    const none=document.createElement('option');none.value='';none.textContent='不投射';select.append(none);
    for(const item of choices){
      const option=document.createElement('option');option.value=item.topic;option.textContent=item.topic;select.append(option);
    }
    const selected=pending.has(stream.id)?pending.get(stream.id):(stream.enabled!==false?stream.topic:'');
    select.value=choices.some(item=>item.topic===selected)?selected:'';
    topicCell.append(select);
    const codecSelect=document.createElement('select');codecSelect.dataset.cameraCodec=stream.id;
    codecSelect.setAttribute('aria-label',`${index+1}号相机视频编码`);
    for(const [value,label] of [['H264','H.264（支持硬编）'],['VP8','VP8（支持 FEC，软件编码）']]){
      const option=document.createElement('option');option.value=value;option.textContent=label;codecSelect.append(option);
    }
    codecSelect.value=codecs.get(stream.id)||stream.codec||config.camera.codec||'H264';
    topicCell.append(codecSelect);
    const status=document.createElement('td');status.className='camera-status';status.dataset.cameraStatus=stream.id;
    status.textContent='正在读取状态…';
    row.append(number,topicCell,status);container.append(row);
  }
}
export function collectCameraStreams(targetConfig = config) {
  const selects=$$('[data-camera-select]');if(!selects.length)return;
  if(!targetConfig.camera || typeof targetConfig.camera !== 'object') targetConfig.camera = {};
  const previous=cameraStreams(targetConfig);
  const choices=projectionTopicChoices();
  targetConfig.camera.streams=selects.map(select=>{
    const stream={...previous.find(item=>item.id===select.dataset.cameraSelect)};
    const topic=select.value;
    const codecSelect=$$('[data-camera-codec]').find(input=>input.dataset.cameraCodec===stream.id);
    if(codecSelect)stream.codec=codecSelect.value;
    if(!topic)return {...stream,enabled:false};
    const item=choices.find(item=>item.topic===topic);
    if(!item)throw new Error('请先在下方自定义话题列表配置图像话题');
    return {...stream,topic,type:item.type,custom_topic:'',enabled:true};
  });
  targetConfig.camera.source='ros';
}
// Prefer the pipeline's common window. Legacy servers still use topic health.
export function cameraActualFps(stream,health) {
  const commonWindow=Number(stream?.fps_window_seconds)>0;
  if(!commonWindow && health && !health.has_data)return 0;
  const fps=Number(commonWindow ? stream.capture_fps : health ? health.hz : stream?.capture_fps);
  return Number.isFinite(fps)&&fps>0?fps:0;
}
export function cameraMetric(value,digits=1,suffix='') {
  return value!=null && Number.isFinite(Number(value)) && Number(value)>=0
    ? `${Number(value).toFixed(digits)}${suffix}` : '--';
}
export function cameraMonitorShortSummary(stream,health) {
  if(!stream)return '未启用 / 尚未应用';
  if(stream.error)return `异常：${stream.error}`;
  const inputFps=cameraActualFps(stream,health);
  const parts=[inputFps>0?'接收中':'等待图像',`输入 ${inputFps.toFixed(1)} FPS`];
  if(stream.webrtc_output_fps!=null)parts.push(`输出 ${cameraMetric(stream.webrtc_output_fps)} FPS`);
  if(stream.webrtc_feedback_received)parts.push(`丢包 ${cameraMetric(stream.webrtc_fraction_lost_pct,2,'%')}`);
  if(stream.webrtc_rtt_ms!=null)parts.push(`RTT ${cameraMetric(stream.webrtc_rtt_ms)} ms`);
  if(stream.webrtc_bitrate_mbps!=null)parts.push(`${cameraMetric(stream.webrtc_bitrate_mbps,2)} Mbps`);
  return parts.join(' · ');
}
export function cameraMonitorSummary(stream,health) {
  if(!stream)return '未启用 / 尚未应用';
  if(stream.error)return `异常：${stream.error}`;
  const inputFps=cameraActualFps(stream,health);
  const submitFps=stream.webrtc_submit_fps ?? stream.webrtc_send_fps;
  const codec=stream.webrtc_codec||stream.codec||'未知';
  const window=Number(stream.fps_window_seconds)>0
    ? `同窗 ${cameraMetric(stream.fps_window_seconds)} s` : '独立统计窗口';
  const receiver=stream.receiver_reported && !stream.receiver_stale
    ? `头显解码 ${cameraMetric(stream.receiver_decoded_fps)} FPS · 渲染回调 ${cameraMetric(stream.receiver_render_fps)} FPS · 冻结 ${cameraMetric(stream.receiver_freeze_duration_ms)} ms`
    : '头显显示帧率 未上报';
  const backend=stream.encoder_backend_actual || '--';
  const qos=stream.media_qos?.state || 'disabled';
  const fec=stream.webrtc_fec;
  const fecText=fec ? `${fec.state}${fec.reason ? '（'+fec.reason+'）' : ''} · 校验包 ${cameraMetric(fec.fec_packets,0)} · 冗余 ${cameraMetric(fec.overhead_pct,1,'%')} · 接收FEC ${cameraMetric(stream.receiver_fec_packets_received,0)}` : '未启用';
  const loss=stream.webrtc_feedback_received
    ? cameraMetric(stream.webrtc_fraction_lost_pct,2,'%') : '未收到反馈';
  return `${inputFps>0?'正在接收':'等待图像'} · ${window} · ROS输入 ${inputFps.toFixed(1)} FPS · 图像解码 ${cameraMetric(stream.decoded_fps)} FPS/${cameraMetric(stream.jpeg_decode_ms)} ms · 编码输入 ${cameraMetric(submitFps)} FPS · RTP输出 ${cameraMetric(stream.webrtc_output_fps)} FPS · ${codec}编码器内 ${cameraMetric(stream.webrtc_encode_ms)} ms · 发送处理 ${cameraMetric(stream.webrtc_submit_to_transport_ms)} ms · 其中传输调用 ${cameraMetric(stream.webrtc_transport_ms)} ms · 本地覆盖 ${cameraMetric(stream.decode_frames_overwritten,0)} 帧/跳帧 ${cameraMetric(stream.webrtc_frames_skipped,0)} 帧 · 网络丢包 ${loss} · ${receiver} · 编码后端 ${backend}${stream.encoder_fallback_reason ? `（回退：${stream.encoder_fallback_reason}）` : ''} · 发送P95/P99 ${cameraMetric(stream.webrtc_submit_to_transport_p95_ms)}/${cameraMetric(stream.webrtc_submit_to_transport_p99_ms)} ms · DSCP ${qos} · FEC ${fecText} · 已配置码率 ${cameraMetric(stream.encoder_configured_bitrate == null ? null : stream.encoder_configured_bitrate/1000000,2)} Mbps/重配 ${cameraMetric(stream.encoder_reconfigurations,0)} 次 · 码率 ${cameraMetric(stream.webrtc_bitrate_mbps,2)}/${cameraMetric(stream.webrtc_target_bitrate_mbps,2)} Mbps · RTT ${cameraMetric(stream.webrtc_rtt_ms)} ms · 头显连接 ${stream.peers||0}`;
}
export function cameraMonitorHelp(stream) {
  const timing=Number(stream?.fps_window_seconds)>0
    ? `各阶段 FPS 使用同一个最近 ${stream.fps_window_seconds} 秒窗口；跨窗口完成的帧可能造成短时帧数差异。`
    : '当前服务尚未提供统一统计窗口。';
  return timing+' 编码器内耗时只覆盖编解码调用。发送处理从提交新帧到最后一个 RTP 包交给本机传输层，包含编码排队、线程唤醒、编码、封包、加密和 UDP 提交；其中传输调用为加密和 UDP 提交部分，不能重复相加。RTP 输出不代表头显接收或显示。覆盖为解码前压缩帧被替换，跳帧为解码后未送入编码器的中间帧，计数按本次连接累计；网络丢包来自头显 RTCP 反馈，与本地跳帧分别统计。接入 receiver.html 或遥测SDK后可回传接收、解码与渲染回调指标；渲染回调不等于物理屏幕显示，未同步时钟不推算端到端延迟。';
}
export function cameraBackendSummary(camera) {
  const streams=(camera?.streams||[]).filter(stream=>!['disabled','stopped'].includes(stream.state));
  if(!streams.length)return '暂无运行中的视频流';
  const labels={jetson:'Jetson GStreamer 硬编',nvenc:'NVENC 硬编',x264:'x264 软件编码','software-vp8':'VP8 软件编码'};
  return streams.map(stream=>{
    const backend=labels[stream.encoder_backend_actual]||'实际编码后端尚未上报';
    const fallback=stream.encoder_fallback_reason?'（已回退，详情见实时监控）':'';
    return `${stream.name||stream.id}：${backend}${fallback} · ${stream.webrtc_codec||stream.codec||'--'}`;
  }).join('；');
}
export function cameraFecHint(camera) {
  if(!camera?.fec?.enabled)return '';
  const streams=(camera.streams?.length?camera.streams:[camera]).filter(stream=>stream.enabled!==false);
  const codecs=streams.map(stream=>String(stream.codec||camera.codec||'H264').toUpperCase());
  if(!codecs.length)return '请先启用需要投射的相机。';
  if(codecs.every(codec=>codec==='VP8'))return 'FEC 将用于 VP8 流；是否生效以保存后的协商状态为准。';
  if(codecs.includes('VP8'))return 'FEC 仅用于 VP8 流；H.264 流继续使用普通视频与 RTX。';
  return '当前相机均为 H.264：本版 FEC 不生效，硬编仍可正常使用。需要 FEC 时请为相机选择 VP8。';
}
export function renderCameraCompatibilityHint() {
  const target=$('#cameraFecCompatibility');if(!target)return;
  const camera={...(config?.camera||{})};
  const toggle=$('[data-path="camera.fec.enabled"]');
  camera.fec={...(camera.fec||{}),enabled:toggle?toggle.checked:Boolean(camera.fec?.enabled)};
  camera.streams=(camera.streams||[]).map(stream=>{
    const codec=$$('[data-camera-codec]').find(input=>input.dataset.cameraCodec===stream.id);
    const topic=$$('[data-camera-select]').find(input=>input.dataset.cameraSelect===stream.id);
    return {...stream,codec:codec?codec.value:stream.codec,enabled:topic?Boolean(topic.value):stream.enabled};
  });
  const text=cameraFecHint(camera);target.textContent=text;target.hidden=!text;
}
export function renderCameraStatus(camera,health={}) {
  const backendStatus=$('#cameraBackendStatus');
  if(backendStatus)backendStatus.textContent=cameraBackendSummary(camera);
  renderCameraCompatibilityHint();
  for(const element of $$('[data-camera-status]')){
    const stream=(camera.streams||[]).find(item=>item.id===element.dataset.cameraStatus);
    element.textContent=cameraMonitorSummary(stream,health[stream?.custom_topic||stream?.topic]);
    element.title=cameraMonitorHelp(stream);
    const topic=document.createElement('div');topic.className='camera-active-topic';
    topic.textContent=stream?`当前生效话题：${stream.custom_topic||stream.topic}`:'保存并应用配置后开始监控';
    element.append(topic);
  }
}
