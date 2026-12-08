// Run with node --test tests/protos/visualizer_sfnode.test.mjs
import assert from 'node:assert/strict';
import test from 'node:test';
import Node from '../../resources/web/wwi/protoVisualizer/Node.js';
import TemplateEngine from '../../resources/web/wwi/protoVisualizer/TemplateEngine.js';

test('JavaScript templates distinguish empty SFNodes from missing properties', () => {
  const shape = new Node('Shape');
  shape.fields.get('appearance').value.setValueFromJavaScript(new Node('Appearance'));
  const engine = new TemplateEngine({major: 2027, revision: 0});
  const render = expression => engine.generateVrml(shape.toJS(true), `%<= ${expression} >%\n`).trim();

  assert.equal(render('fields.geometry.value === null'), 'true');
  assert.equal(render('fields.appearance.defaultValue === null'), 'true');
  assert.equal(render('fields.appearance.value.node_name'), 'Appearance');
  assert.equal(render('fields.appearance.value.fields.texture.value === null'), 'true');
  assert.equal(render('fields.appearance.value.fields.missing === undefined'), 'true');
});
