const assert = require('assert').strict;
const fs = require('fs');
const vm = require('vm');

const html = fs.readFileSync(process.argv[2], 'utf8');
const script = html.split('<script>')[1].split('</script>')[0];

const canvas = {
  getContext() {
    return {
      fillRect() {},
      strokeRect(x, y, width, height) {
        assert(x >= 0 && y >= 0 && x + width <= 596 && y + height <= 788);
      },
    };
  },
};
const nodes = {
  variant: { value: 'stress47' },
  box: { value: 'A' },
  angle: { value: '-1' },
  orig: canvas,
  rev: canvas,
  left: {},
  right: {},
};
vm.runInNewContext(script, { document: { getElementById: id => nodes[id] } });

const angles = [-1, 0, 90];
const original = { A: [6, 0, 6], B: [42, 0, 42] };
const stress47 = { A: [159, 109, 50], B: [389, 227, 162] };

for (const box of ['A', 'B']) {
  nodes.box.value = box;
  for (const variant of ['stress47', 'paired26']) {
    nodes.variant.value = variant;
    const revised = variant === 'stress47' ? stress47 : original;
    for (const [index, angle] of angles.entries()) {
      nodes.angle.value = String(angle);
      nodes.angle.onchange();
      const selection = `${box} ${variant} ${angle}°`;
      assert.equal(parseInt(nodes.left.textContent, 10), original[box][index], `Original ${selection}`);
      assert.equal(parseInt(nodes.right.textContent, 10), revised[box][index], `Revised ${selection}`);
    }
  }
}
console.log('12 offline comparison combinations passed');
