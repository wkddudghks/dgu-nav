// 화면 선택 막대: 모든 페이지 맨 위에 붙음 (<script src="/nav.js"></script>)
//  실험 공간(핸드폰, 자동차) · 신공학관 길찾기 · 장애물 대응 | 개선 방안(커넥톰이란?, 커넥톰 비교, 커넥톰 판단, 시뮬레이션, 주행 기록)
//  밝은 화면(토스 스타일)과 Pretendard 글꼴도 여기서 모든 페이지에 적용
(function () {
  // 메뉴: 실험 공간(핸드폰·자동차) · 신공학관 길찾기 · 장애물 대응 | 개선 방안(커넥톰 비교·커넥톰 판단·주행 기록)
  //  묶음 메뉴는 누르면 첫 화면으로 가고, 그 안에서는 위쪽 하위 탭으로 옮겨 다님
  const MENU = [
    { label: '실험 공간', items: [
      { href: '/phone.html', match: ['/', '/phone.html', '/room.html'], label: '핸드폰' },
      { href: '/car.html',   match: ['/car.html'],                      label: '자동차' } ] },
    { href: '/index.html', match: ['/index.html'], label: '신공학관 길찾기' },
    { href: '/avoid.html', match: ['/avoid.html'], label: '장애물 대응' },
    { sep: true },
    { label: '개선 방안', items: [
      { href: '/connectome.html', match: ['/connectome.html'], label: '커넥톰이란?' },
      { href: '/brain.html',   match: ['/brain.html'],   label: '커넥톰 비교' },
      { href: '/worm.html',    match: ['/worm.html'],    label: '커넥톰 판단' },
      { href: '/sim.html',     match: ['/sim.html'],     label: '시뮬레이션' },
      { href: '/results.html', match: ['/results.html'], label: '주행 기록' } ] },
  ];
  const here = location.pathname;
  const css = `
    body { font-family: Pretendard, system-ui, "Apple SD Gothic Neo", "Malgun Gothic", sans-serif !important; -webkit-font-smoothing:antialiased; }
    .dgu-nav { position:sticky; top:0; z-index:20; display:flex; align-items:center; gap:4px; padding:10px 16px; overflow-x:auto; scrollbar-width:none;
               background:rgba(255,255,255,.92); backdrop-filter:saturate(180%) blur(12px); border-bottom:1px solid #f2f4f6; }
    .dgu-nav::-webkit-scrollbar { display:none; }
    .dgu-nav .brand { color:#191f28; font-size:16px; font-weight:800; margin-right:12px; white-space:nowrap; letter-spacing:-0.02em; }
    .dgu-nav .brand i { font-style:normal; color:#3182f6; }
    .dgu-nav a { display:flex; align-items:baseline; gap:5px; padding:8px 12px; border-radius:10px; text-decoration:none; white-space:nowrap;
                 color:#6b7684; font-size:15px; font-weight:600; transition:background .15s, color .15s; }
    .dgu-nav a small { color:#b0b8c1; font-weight:500; font-size:12px; }
    .dgu-nav a:hover { background:#f2f4f6; color:#333d4b; }
    .dgu-nav a.on { background:#e8f3ff; color:#1b64da; }
    .dgu-nav a.on small { color:#64a8ff; }
    input[type=range] { -webkit-appearance:none; appearance:none; height:6px; border-radius:999px; background:#e5e8eb; outline:none; }
    input[type=range]::-webkit-slider-thumb { -webkit-appearance:none; width:20px; height:20px; border-radius:50%; background:#fff;
      border:0; box-shadow:0 0 0 5px var(--c, var(--W, #3182f6)) inset, 0 1px 4px rgba(0,0,0,.15); cursor:pointer; }
    input[type=range]::-moz-range-thumb { width:20px; height:20px; border-radius:50%; background:#fff; border:5px solid var(--c, var(--W, #3182f6)); cursor:pointer; }
    .dgu-nav .sep { width:1px; height:20px; background:#e5e8eb; margin:0 6px; flex:none; }
    .dgu-nav a.imp { color:#6b7684; }
    .dgu-nav a.imp b { display:inline-block; font-size:11px; font-weight:700; color:#3182f6; background:#e8f3ff; border-radius:6px; padding:2px 6px; margin-right:2px; }
    .dgu-nav a.imp.on b { background:#3182f6; color:#fff; }
    .dgu-sub { display:flex; align-items:center; gap:10px; padding:12px 16px 0; max-width:1232px; margin:0 auto; flex-wrap:wrap; }
    .dgu-sub.in { padding:0; margin:0 0 4px; max-width:none; }
    .dgu-sub .eyebrow { font-size:14px; font-weight:700; color:#3182f6; }
    .dgu-sub .seg { display:inline-flex; background:#e5e8eb; border-radius:12px; padding:3px; gap:2px; }
    .dgu-sub .seg a { padding:7px 14px; border-radius:10px; font-size:14px; font-weight:600; color:#6b7684; text-decoration:none; white-space:nowrap; }
    .dgu-sub .seg a.on { background:#fff; color:#191f28; box-shadow:0 1px 3px rgba(0,0,0,.08); }
    @media (max-width: 560px) { .dgu-nav a small { display:none; } .dgu-nav .brand { display:none; } }
  `;
  if (!document.querySelector('link[data-pretendard]')) {
    const f = document.createElement('link');
    f.rel = 'stylesheet'; f.dataset.pretendard = '1';
    f.href = 'https://cdn.jsdelivr.net/gh/orioncactus/pretendard@v1.3.9/dist/web/static/pretendard.min.css';
    document.head.appendChild(f);
  }
  const style = document.createElement('style');
  style.textContent = css;
  document.head.appendChild(style);
  const nav = document.createElement('nav');
  nav.className = 'dgu-nav';
  const link = p => `<a href="${p.href}" class="${p.match.includes(here) ? 'on' : ''}">${p.label}</a>`;
  const group = MENU.find(m => m.items && m.items.some(p => p.match.includes(here)));
  nav.innerHTML = '<span class="brand"><i>DGU</i> 길안내</span>' + MENU.map(m =>
    m.sep ? '<span class="sep"></span>'
    : m.items ? `<a href="${m.items[0].href}" class="${m === group ? 'on' : ''}">${m.label}</a>`
    : link(m)).join('');
  document.body.prepend(nav);
  if (group) {   // 묶음 메뉴 안의 페이지: 하위 탭
    const sub = document.createElement('div');
    sub.className = 'dgu-sub';
    sub.innerHTML = `<span class="eyebrow">${group.label}</span><span class="seg">` + group.items.map(link).join('') + '</span>';
    nav.after(sub);
    document.addEventListener('DOMContentLoaded', () => {   // 본문 폭에 맞춰 본문 맨 위로 옮김
      const host = document.querySelector('.wrap');
      if (host) { sub.classList.add('in'); host.prepend(sub); }
    });
  }
  // 페이지 body에 여백(padding)이 있으면 막대를 화면 끝까지 늘림
  const cs = getComputedStyle(document.body);
  const pt = parseFloat(cs.paddingTop) || 0, pl = parseFloat(cs.paddingLeft) || 0, pr = parseFloat(cs.paddingRight) || 0;
  if (pt || pl || pr) nav.style.margin = `${-pt}px ${-pr}px ${pt}px ${-pl}px`;
})();
