const ELK = require('elkjs');
const fs = require('fs');
const path = require('path');

const elk = new ELK({
  defaultLayoutOptions: {
    'elk.algorithm': 'layered',
    'elk.direction': 'RIGHT'
  }
});

// 使用脚本自身目录定位 reproduce_elk.json
const input = fs.readFileSync(path.join(__dirname, 'reproduce_elk.json'), 'utf8');
const graph = JSON.parse(input);

elk.layout(graph)
  .then(g => {
    if (!g.children || g.children.length === 0) {
      console.log('No children in result');
      return;
    }
    const n1 = g.children.find(n => n.id === 'inst_cpu') || g.children[0];
    const n2 = g.children.find(n => n.id === 'inst_mem') || g.children[1];

    console.log('N1:', n1.id, 'x:', n1.x, 'y:', n1.y);
    console.log('N2:', n2.id, 'x:', n2.x, 'y:', n2.y);
    
    if (g.edges && g.edges.length > 0) {
      const e = g.edges[0];
      const s = e.sections ? e.sections[0] : null;
      if (s) {
        console.log('Edge Start:', s.startPoint);
        console.log('Edge End:', s.endPoint);
      }
    }
    
    if(n1.ports) n1.ports.forEach(p => console.log('N1 Port:', p.id, p.x, p.y));
    if(n2.ports) n2.ports.forEach(p => console.log('N2 Port:', p.id, p.x, p.y));
  })
  .catch(err => console.error('Error:', err));
