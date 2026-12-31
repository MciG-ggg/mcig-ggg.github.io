/*
 * Sveltia's default Markdown preview does not understand the blog's remark
 * attribute syntax. Apply the image attributes the blog supports (width,
 * height, style, class and id) to the rendered preview, and remove the raw
 * `{width=600}` text.
 */
(() => {
	const PREVIEW_SELECTOR = "[data-rich-text-preview]";
	const SKIP_SELECTOR = "pre, code, textarea, script, style, [contenteditable='true']";
	const ATTR_RE = /(?:#([^\s.#}]+))|(?:\.([^\s.#}]+))|([a-zA-Z0-9_-]+)(?:=(?:"([^"]*)"|'([^']*)'|([^\s}]+)))?/g;

	function parseAttributes(content) {
		const attributes = {};
		let match;

		ATTR_RE.lastIndex = 0;

		while ((match = ATTR_RE.exec(content)) !== null) {
			const [, id, className, key, doubleQuoted, singleQuoted, bare] = match;

			if (id) {
				attributes.id = id;
			} else if (className) {
				attributes.class = attributes.class ? `${attributes.class} ${className}` : className;
			} else if (key) {
				attributes[key] = doubleQuoted ?? singleQuoted ?? bare ?? "";
			}
		}

		return attributes;
	}

	function applyImageAttributes(image, attributes) {
		const { width, height, style, class: className, id } = attributes;

		if (width !== undefined) {
			image.style.width = /^\d+(?:\.\d+)?$/.test(width) ? `${width}px` : width;
			image.style.height = height === undefined ? "auto" : image.style.height;
		}

		if (height !== undefined) {
			image.style.height = /^\d+(?:\.\d+)?$/.test(height) ? `${height}px` : height;
		}

		if (style) {
			image.style.cssText += `;${style}`;
		}

		if (className) {
			className.split(/\s+/).forEach((name) => name && image.classList.add(name));
		}

		if (id) {
			image.id = id;
		}
	}

	function previousImage(node) {
		let previous = node.previousSibling;

		while (previous) {
			if (previous.nodeType === Node.TEXT_NODE && !previous.nodeValue?.trim()) {
				previous = previous.previousSibling;
				continue;
			}

			if (previous.nodeType === Node.ELEMENT_NODE && previous.tagName === "BR") {
				previous = previous.previousSibling;
				continue;
			}

			break;
		}

		return previous?.nodeType === Node.ELEMENT_NODE && previous.tagName === "IMG" ? previous : null;
	}

	function processPreview(root) {
		const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT);
		const nodes = [];
		let current;

		while ((current = walker.nextNode())) {
			nodes.push(current);
		}

		for (const node of nodes) {
			const text = node.nodeValue ?? "";
			const match = /^\s*\{([^{}]+)\}\s*/.exec(text);

			if (!match || node.parentElement?.closest(SKIP_SELECTOR)) {
				continue;
			}

			const image = previousImage(node);

			if (!image) {
				continue;
			}

			const attributes = parseAttributes(match[1]);
			const applicable =
				"width" in attributes ||
				"height" in attributes ||
				"style" in attributes ||
				"class" in attributes ||
				"id" in attributes;

			if (!applicable) {
				continue;
			}

			applyImageAttributes(image, attributes);

			const rest = text.slice(match[0].length);

			if (rest.trim()) {
				node.nodeValue = rest;
			} else {
				node.remove();
			}
		}
	}

	function scan() {
		document.querySelectorAll(PREVIEW_SELECTOR).forEach(processPreview);
	}

	let scheduled = false;

	function schedule() {
		if (scheduled) {
			return;
		}

		scheduled = true;
		requestAnimationFrame(() => {
			scheduled = false;
			scan();
		});
	}

	new MutationObserver(schedule).observe(document.body, {
		childList: true,
		characterData: true,
		subtree: true
	});

	schedule();
})();
