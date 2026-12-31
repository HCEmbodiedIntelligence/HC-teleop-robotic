const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const assert = require('node:assert/strict');

const src = fs.readFileSync(path.join(__dirname, '../middleware/core/static/modules/recording.js'), 'utf8');
const body = src.slice(src.indexOf('export function updateReadinessBanner'), src.indexOf('export let editingRecordingItem')).replace('export ', '');
const elements = {};
const render = new Function('$', 'config', 'latestTopicHealth', body+'; return updateReadinessBanner;')(
  id => elements[id] ??= {}, {ros: {subscriptions: [{topic: '/old', outputs: ['record']}]}}, {'/old': {state: 'ok'}}
);
const text = () => elements['#recordingReadinessText'].textContent;
const style = () => elements['#recordingReadinessBanner'].className;

test('managed banner reports the effective selection and simulated sources', () => {
  const summary = {
    ready: true, scope: 'locked_observations', waiting_for_actions: ['/a','/b','/c'], topic_count: 21,
    sensor_sources: {hands: 'simulated', left_wrist: 'simulated', right_wrist: 'simulated', head: 'physical'}
  };
  render({recording_readiness: summary});
  assert.match(style(), /ready$/);
  assert.match(text(), /18 路观测.*3 路动作/);
  assert.match(text(), /双手.*左腕.*右腕.*模拟.*本机/);
  assert.doesNotMatch(text(), /头部/);
  render({recording_readiness: {...summary, ready: false, reason: '左腕深度未就绪'}});
  assert.match(style(), /warn$/);
  assert.match(text(), /左腕深度未就绪/);
  render({recording_readiness: {...summary, scope: 'with_actions', waiting_for_actions: [], sensor_sources: {}}});
  assert.match(text(), /21 路/);
  assert.doesNotMatch(text(), /模拟/);
  render({});
  assert.match(text(), /1 个话题/);
});
