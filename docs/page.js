(function () {
  var root = document.documentElement;
  var btn = document.getElementById('themeToggle');
  var stored = localStorage.getItem('theme');
  function apply(mode) {
    if (mode === 'dark' || mode === 'light') {
      root.setAttribute('data-theme', mode);
      btn.textContent = 'MODE: ' + mode.toUpperCase();
    } else {
      root.removeAttribute('data-theme');
      btn.textContent = 'MODE: AUTO';
    }
  }
  apply(stored);
  btn.addEventListener('click', function () {
    var current = root.getAttribute('data-theme');
    var next = current === 'dark' ? 'light' : current === 'light' ? null : 'dark';
    if (next) { localStorage.setItem('theme', next); } else { localStorage.removeItem('theme'); }
    apply(next);
  });
})();

/* ---------- tabs, driven by the URL hash so every tab is a real, shareable link ---------- */
(function () {
  var tabIds = ['overview', 'kernel', 'ros2', 'phase10', 'phase15'];
  var tabs = Array.prototype.slice.call(document.querySelectorAll('.tab'));
  var panels = {};
  tabIds.forEach(function (id) { panels[id] = document.getElementById('tab-' + id); });

  // sub-section ids that live inside a tab, so a link like #run or #p7c
  // still opens the right tab first, then scrolls to that anchor. The
  // ROS2 tab (Part 2) bundles Phases 0-9 -- Foundation, 7a-d, 8, 9 --
  // as anchors within one tab rather than separate top-level tabs, so
  // the tab bar stays short and every phase's "which part" is
  // unambiguous instead of implied by tab position.
  var sectionToTab = {
    why: 'kernel', architecture: 'kernel', roadmap: 'kernel', api: 'kernel',
    tests: 'kernel', validation: 'kernel', 'field-notes': 'kernel', run: 'kernel',
    'p0-6': 'ros2', p7a: 'ros2', p7b: 'ros2', p7c: 'ros2', p7d: 'ros2',
    phase8: 'ros2', phase9: 'ros2',
    p10: 'phase10', p11: 'phase10', p12: 'phase10', p13: 'phase10', p14: 'phase10'
  };

  function resolveTab(hash) {
    hash = (hash || '').replace('#', '');
    if (tabIds.indexOf(hash) !== -1) { return { tab: hash, anchor: null }; }
    if (sectionToTab[hash]) { return { tab: sectionToTab[hash], anchor: hash }; }
    return { tab: 'overview', anchor: null };
  }

  function activate(tabId, anchor, skipScroll) {
    if (tabIds.indexOf(tabId) === -1) { tabId = 'overview'; }
    var changed = !panels[tabId].classList.contains('active'); // jump to another tab, glide within one
    tabIds.forEach(function (id) {
      if (panels[id]) { panels[id].classList.toggle('active', id === tabId); }
    });
    tabs.forEach(function (t) {
      var on = t.getAttribute('data-tab') === tabId;
      t.classList.toggle('active', on);
      if (on) { t.setAttribute('aria-current', 'page'); t.parentNode.scrollLeft = t.offsetLeft - 24; } else { t.removeAttribute('aria-current'); }
    });
    if (!skipScroll) {
      if (anchor) {
        var el = document.getElementById(anchor);
        if (el) { requestAnimationFrame(function () { el.scrollIntoView({ block: 'start', behavior: changed ? 'instant' : 'auto' }); }); }
      } else {
        window.scrollTo({ top: 0, behavior: changed ? 'instant' : 'auto' });
      }
    }
  }

  // plain hyperlinks with data-tab-link jump straight to a tab (or to
  // their section in it) without fighting the browser's own hash-scroll behavior
  document.addEventListener('click', function (e) {
    var link = e.target.closest ? e.target.closest('a[data-tab-link], a[data-tab]') : null;
    if (!link) { return; }
    var r = resolveTab(link.hash);
    e.preventDefault();
    history.pushState(null, '', link.hash);
    activate(r.tab, r.anchor, false);
  });

  window.addEventListener('hashchange', function () {
    var r = resolveTab(location.hash);
    activate(r.tab, r.anchor, false);
  });

  var initial = resolveTab(location.hash);
  activate(initial.tab, initial.anchor, false);
})();

(function () {
  console.log('%c rtos-kernel-from-scratch ', 'background:#d90f2e;color:#fff;font-family:monospace;padding:3px 8px;');
  console.log('%cscheduler_run() started. you found devtools — hi.\nsource: https://github.com/vsntll/RTOS-Kernel-From-Scratch', 'color:#8891a0;font-family:monospace;');
})();

(function () {
  var sequence = ['ArrowUp','ArrowUp','ArrowDown','ArrowDown','ArrowLeft','ArrowRight','ArrowLeft','ArrowRight','b','a'];
  var pos = 0;
  var toast = document.getElementById('eggToast');
  var timers = [];

  function clearTimers() { timers.forEach(clearTimeout); timers = []; }

  function runInversionDemo() {
    clearTimers();
    var overviewWasActive = document.getElementById('tab-overview').classList.contains('active');
    if (!overviewWasActive) { return; } // the scope diagram only exists on the overview tab
    document.body.classList.add('egg-panic');
    document.querySelector('[data-run="inversion"]').click();
    toast.classList.remove('resolved');
    toast.classList.add('show');
    timers.push(setTimeout(function () {
      toast.classList.add('resolved');
    }, 1800));
    timers.push(setTimeout(function () {
      toast.classList.remove('show');
      document.body.classList.remove('egg-panic');
    }, 4200));
    timers.push(setTimeout(function () {
      toast.classList.remove('resolved');
    }, 4500));
  }

  document.addEventListener('keydown', function (e) {
    var key = e.key.length === 1 ? e.key.toLowerCase() : e.key;
    pos = key === sequence[pos] ? pos + 1 : (key === sequence[0] ? 1 : 0);
    if (pos === sequence.length) {
      pos = 0;
      runInversionDemo();
    }
  });
})();
