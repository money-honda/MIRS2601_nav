/* Additive canvas editor. The caller supplies map-frame pixel transforms and API access. */
export class WallEditor {
  constructor(canvas, pixelToWorld, worldToPixel, onChange, request) {
    this.canvas = canvas; this.pixelToWorld = pixelToWorld;
    this.worldToPixel = worldToPixel; this.onChange = onChange; this.request = request;
    this.walls = []; this.enabled = false; this.first = null;
    canvas.addEventListener('click', this.click, true);
  }
  click = event => {
    if (!this.enabled) return;
    event.preventDefault(); event.stopImmediatePropagation();
    const r = this.canvas.getBoundingClientRect();
    const p = this.pixelToWorld(event.clientX-r.left, event.clientY-r.top);
    if (!this.first) this.first = [p.x,p.y];
    else {
      const wall = [this.first,[p.x,p.y]]; this.first = null;
      if (Math.hypot(wall[1][0]-wall[0][0],wall[1][1]-wall[0][1]) >= .05) {
        this.walls.push(wall); this.onChange(this.walls);
      }
    }
  };
  setEnabled(value) { this.enabled = Boolean(value); this.first = null; this.canvas.style.cursor = this.enabled ? 'crosshair' : ''; }
  undo() { this.walls.pop(); this.onChange(this.walls); }
  clear() { this.walls = []; this.first = null; this.onChange(this.walls); }
  draw(ctx) {
    ctx.save(); ctx.strokeStyle = '#d0182b'; ctx.lineWidth = 5; ctx.setLineDash([8,5]);
    for (const [[ax,ay],[bx,by]] of this.walls) { ctx.beginPath(); ctx.moveTo(...this.worldToPixel(ax,ay)); ctx.lineTo(...this.worldToPixel(bx,by)); ctx.stroke(); }
    if (this.first) { ctx.fillStyle = '#d0182b'; ctx.beginPath(); ctx.arc(...this.worldToPixel(...this.first),5,0,Math.PI*2); ctx.fill(); }
    ctx.restore();
  }
  async save() { await this.request('POST', '/walls', {walls:this.walls}); }
  async load() { const data = await this.request('GET', '/walls'); this.walls = data.walls; this.onChange(this.walls); }
}
