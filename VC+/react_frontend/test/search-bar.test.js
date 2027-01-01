const { after, afterEach, test } = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

// React DOM checks for a browser when it is first imported.
const dom = new JSDOM("<!doctype html><html><body></body></html>");
global.window = dom.window;
global.document = dom.window.document;
if (typeof navigator === "undefined") {
  global.navigator = dom.window.navigator;
}
global.HTMLElement = dom.window.HTMLElement;
global.Node = dom.window.Node;

require("@babel/register")({
  presets: [
    ["@babel/preset-env", { targets: { node: "current" } }],
    "@babel/preset-react",
  ],
});

const React = require("react");
const { cleanup, fireEvent, render } = require("@testing-library/react");
const SearchBar = require("../src/components/SearchBar").default;
const HomepageContext = require("../src/contexts/HomepageContext").default;

afterEach(cleanup);
after(() => dom.window.close());

test("search sends lowercase terms and clears the homepage filter", () => {
  const queries = [];
  const value = { setSearchBarText: (text) => queries.push(text) };
  const { getByRole } = render(
    React.createElement(
      HomepageContext.Provider,
      { value },
      React.createElement(SearchBar)
    )
  );

  const search = getByRole("textbox", { name: "search" });
  fireEvent.change(search, { target: { value: "Line FOLLOWER" } });
  fireEvent.change(search, { target: { value: "" } });
  assert.deepEqual(queries, ["line follower", ""]);
});
