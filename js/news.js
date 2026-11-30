async function loadNews() {
    const container = document.getElementById('news-container');
    if (!container) return;

    try {
        const res = await fetch('/data/news.json');
        const limit = parseInt(container.dataset.limit, 10);
        const posts = (await res.json()).slice(0, limit > 0 ? limit : undefined);

        if (!posts.length) {
            showEmpty(container);
            return;
        }

        const grid = document.createElement('div');
        grid.className = 'news-grid';
        grid.innerHTML = posts.map(post => {
            const url = `/news/${post.slug}.html`;
            const media = post.image ? `
                <a class="news-media" href="${url}" tabindex="-1" aria-hidden="true">
                    <img src="${post.image}" alt="${post.imageAlt || ''}" loading="lazy" decoding="async"${post.imagePosition ? ` style="object-position:${post.imagePosition}"` : ''}>
                </a>` : '';
            return `
            <article class="news-card blueprint">
                ${media}
                <div class="news-card-body">
                    <div class="news-date">${post.category ? `<span class="news-category">${post.category}</span>` : ''}${post.date}</div>
                    <h3><a href="${url}">${post.title}</a></h3>
                    <p>${post.summary}</p>
                    <a href="${url}" class="read-more">Read more →</a>
                </div>
                <i class="corner tl"></i><i class="corner tr"></i><i class="corner bl"></i><i class="corner br"></i>
            </article>`;
        }).join('');
        container.innerHTML = '';
        container.appendChild(grid);
    } catch {
        showEmpty(container);
    }
}

function showEmpty(container) {
    container.innerHTML = `
        <div class="blueprint empty-state">
            <div class="kicker">Connection issue</div>
            <h3>Updates Aren't Loading Right Now</h3>
            <p>Refresh the page, or email us directly and we'll fill you in.</p>
            <a class="btn btn-secondary" href="mailto:info@hadeonrobotics.com?subject=News%20Update" style="padding:10px 20px;font-size:16px;letter-spacing:0.04em;text-transform:uppercase;white-space:nowrap">Email Hadeon</a>
            <i class="corner tl"></i><i class="corner tr"></i><i class="corner bl"></i><i class="corner br"></i>
        </div>`;
}

loadNews();
