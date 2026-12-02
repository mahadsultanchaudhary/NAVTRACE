"use strict";
document.querySelectorAll("#tabs button").forEach(function (button) {
  button.addEventListener("click", function () {
    document.querySelectorAll("#tabs button, .area").forEach(function (el) {
      el.classList.remove("active");
    });
    button.classList.add("active");
    document.getElementById(button.dataset.area).classList.add("active");
  });
});
