// EN / 中文 switch for pages containing <div class="lang-block" data-lang="..."> blocks
// (used by the Paper Reading notes). The choice is remembered across pages;
// ?lang=zh or ?lang=en in the URL overrides it.
(function () {
  var KEY = "noteLang";
  var LABELS = { en: "English", zh: "中文" };

  function currentLang() {
    var q = new URLSearchParams(location.search).get("lang");
    if (q === "en" || q === "zh") return q;
    try { return localStorage.getItem(KEY) === "zh" ? "zh" : "en"; } catch (e) { return "en"; }
  }

  function apply(lang) {
    document.documentElement.setAttribute("data-note-lang", lang);
    document.querySelectorAll(".lang-switch button").forEach(function (b) {
      b.setAttribute("aria-pressed", b.dataset.lang === lang ? "true" : "false");
    });
    // Hide table-of-contents entries for headings in the hidden language
    document.querySelectorAll(".md-nav--secondary a.md-nav__link[href^='#']").forEach(function (a) {
      var target = document.getElementById(decodeURIComponent(a.getAttribute("href").slice(1)));
      var block = target && target.closest(".lang-block");
      a.parentElement.style.display = block && block.dataset.lang !== lang ? "none" : "";
    });
  }

  function init() {
    var blocks = document.querySelectorAll(".md-content .lang-block");
    if (!blocks.length) return;
    if (!document.querySelector(".lang-switch")) {
      var bar = document.createElement("div");
      bar.className = "lang-switch";
      bar.setAttribute("role", "group");
      bar.setAttribute("aria-label", "Language");
      Object.keys(LABELS).forEach(function (lang) {
        var b = document.createElement("button");
        b.type = "button";
        b.dataset.lang = lang;
        b.textContent = LABELS[lang];
        b.addEventListener("click", function () {
          try { localStorage.setItem(KEY, lang); } catch (e) {}
          apply(lang);
        });
        bar.appendChild(b);
      });
      blocks[0].parentNode.insertBefore(bar, blocks[0]);
    }
    apply(currentLang());
  }

  if (window.document$) document$.subscribe(init);
  else document.addEventListener("DOMContentLoaded", init);
})();
