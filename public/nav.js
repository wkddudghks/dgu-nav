// 화면 선택 막대: 모든 페이지 맨 위에 붙음 (<script src="/nav.js"></script>)
//  실험 공간 · 내 폰 위치 · 자동차 부르기 · 신공학관 길찾기 · 주행 기록 · 커넥톰 비교 · 커넥톰 판단 · 장애물 대응
//  밝은 화면(토스 스타일)과 Pretendard 글꼴도 여기서 모든 페이지에 적용
(function () {
  const PAGES = [
    { href: '/room.html',    match: ['/', '/room.html'], label: '실험 공간', sub: '스테이션 배치' },
    { href: '/phone.html',   match: ['/phone.html'],     label: '내 폰 위치', sub: '' },
    { href: '/car.html',     match: ['/car.html'],       label: '자동차 부르기', sub: '' },
    { href: '/index.html',   match: ['/index.html'],     label: '신공학관 길찾기', sub: '6층' },
    { href: '/results.html', match: ['/results.html'],   label: '주행 기록', sub: '' },
    { href: '/brain.html',   match: ['/brain.html'],     label: '커넥톰 비교', sub: '' },
    { href: '/worm.html',    match: ['/worm.html'],      label: '커넥톰 판단', sub: '' },
    { href: '/avoid.html',   match: ['/avoid.html'],     label: '장애물 대응', sub: '' },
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
  nav.innerHTML = '<span class="brand"><i>DGU</i> 길안내</span>' + PAGES.map(p =>
    `<a href="${p.href}" class="${p.match.includes(here) ? 'on' : ''}">${p.label}${p.sub ? ` <small>${p.sub}</small>` : ''}</a>`).join('');
  document.body.prepend(nav);
  // 페이지 body에 여백(padding)이 있으면 막대를 화면 끝까지 늘림
  const cs = getComputedStyle(document.body);
  const pt = parseFloat(cs.paddingTop) || 0, pl = parseFloat(cs.paddingLeft) || 0, pr = parseFloat(cs.paddingRight) || 0;
  if (pt || pl || pr) nav.style.margin = `${-pt}px ${-pr}px ${pt}px ${-pl}px`;
})();
